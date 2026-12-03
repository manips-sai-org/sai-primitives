#include "RajagopalSingularity.h"
#include <Eigen/Eigenvalues>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>

using namespace Eigen;
using Robot = std::shared_ptr<SaiModel::SaiModel>;
const std::filesystem::path folder = RAJAGOPAL_FOLDER;

void setState(const Robot& robot, const VectorXd& q) {
    robot->setQ(q);
    robot->setDq(VectorXd::Zero(robot->dof()));
    robot->updateModel(true);
}

double curvature(const Robot& robot, const std::string& link, const VectorXd& u, const VectorXd& v) {
    const auto H = robot->getJacobianDerivative(link, Vector3d::Zero());
    VectorXd second = VectorXd::Zero(6);
    for (int j = 0; j < robot->dof(); ++j) second += v(j) * H[j] * v;
    return std::abs(u.dot(second));
}

const std::vector<std::string> links(Rajagopal::link_names.begin(), Rajagopal::link_names.end());

void scan(const Robot& robot) {
    std::ofstream out(folder / "scan.csv");
    out << "sample,link,direction,lambda,sigma,curvature\n";
    std::ofstream postures(folder / "scan_postures.csv");
    postures << "sample";
    for (const auto& name : robot->jointNames()) postures << ',' << name;
    postures << '\n';
    std::mt19937 rng(2015);
    const auto limits = robot->jointLimits();
    for (int s = 0; s < 300; ++s) {
        VectorXd q = VectorXd::Zero(robot->dof());
        for (int i = 0; i < robot->dof(); ++i) {
            std::uniform_real_distribution<double> uniform(limits[i].position_lower, limits[i].position_upper);
            q(i) = s == 0 ? 0 : uniform(rng);
        }
        setState(robot, q);
        postures << s;
        for (int i = 0; i < q.size(); ++i) postures << ',' << std::setprecision(12) << q(i);
        postures << '\n';
        MatrixXd N = MatrixXd::Identity(robot->dof(), robot->dof());
        for (size_t task_index = 0; task_index < links.size(); ++task_index) {
            const auto& link = links[task_index];
            MatrixXd J = robot->JWorldFrame(link);
            if (!Rajagopal::poseTask(task_index)) J.topRows(3).setZero();
            J = J * N;
            JacobiSVD<MatrixXd> svd(J, ComputeThinU | ComputeThinV);
            SelfAdjointEigenSolver<MatrixXd> eig(J * robot->MRegInv() * J.transpose());
            const auto H = robot->getJacobianDerivative(link, Vector3d::Zero());
            for (int k = 0; k < 6; ++k) {
                VectorXd v = N * svd.matrixV().col(k);
                if (v.norm() > 1e-12) v.normalize();
                VectorXd second = VectorXd::Zero(6);
                for (int j = 0; j < robot->dof(); ++j) second += v(j) * H[j] * v;
                double c = std::abs(svd.matrixU().col(k).dot(second));
                out << std::setprecision(12) << s << ',' << link << ',' << k << ',' << eig.eigenvalues()(5-k) << ',' << svd.singularValues()(k) << ',' << c;
                out << '\n';
            }
            VectorXd inverse = eig.eigenvalues().unaryExpr([](double x) { return x > 1e-8 ? 1.0/x : 0.0; });
            MatrixXd pinv = eig.eigenvectors() * inverse.asDiagonal() * eig.eigenvectors().transpose();
            N = (MatrixXd::Identity(robot->dof(), robot->dof()) - robot->MRegInv() * J.transpose() * pinv * J) * N;
        }
        if (s % 50 == 0) std::cout << "Scanned hierarchy " << s << std::endl;
    }
}

VectorXd neutral(const Robot& robot) {
    VectorXd q = VectorXd::Zero(robot->dof());
    for (const auto& side : {"r", "l"}) {
        q(robot->jointIndex(std::string("knee_angle_") + side)) = 0.6;
        q(robot->jointIndex(std::string("elbow_flex_") + side)) = 0.8;
        q(robot->jointIndex(std::string("arm_add_") + side)) = -0.4;
        q(robot->jointIndex(std::string("pro_sup_") + side)) = 0.4;
    }
    return q;
}

void sweep(const Robot& robot) {
    std::ofstream out(folder / "sweep.csv");
    out << "joint,value,link,direction,lambda,sigma,type,curvature,admissible_curvature\n";
    for (const auto& joint : {"knee_angle_r", "knee_angle_l", "elbow_flex_r", "elbow_flex_l", "lumbar_bending", "arm_add_r", "arm_add_l"}) {
        Rajagopal::Hierarchy hierarchy(robot);
        for (int k = 0; k <= 160; ++k) {
            VectorXd q = neutral(robot);
            const int j = robot->jointIndex(joint);
            const auto limit = robot->jointLimits()[j];
            q(j) = limit.position_lower + (limit.position_upper - limit.position_lower) * k / 160.0;
            setState(robot, q);
            hierarchy.update();
            for (const auto& task : hierarchy.tasks) {
                if (task.blocked) continue;
                const auto& h = *task.handler;
                const auto& e = h.getSingularEigenValues();
                out << joint << ',' << q(j) << ',' << task.link << ",-1," << e(task.rank-1) << ',' << h.getSingularValues()(task.rank-1) << ",0,0,0\n";
                for (const auto& singularity : h.getActiveSingularities()) {
                    out << joint << ',' << q(j) << ',' << task.link << ",0," << singularity.lambda << ',' << singularity.sigma << ',' << singularity.type << ',' << curvature(robot, task.link, singularity.u, singularity.v) << ',' << curvature(robot, task.link, singularity.u, (task.Nprec * singularity.v).normalized()) << '\n';
                }
            }
        }
        std::cout << "Swept " << joint << std::endl;
    }
}

void validateClassification(const Robot& robot, int seed, int samples) {
    if (samples < 1) throw std::invalid_argument("Samples must be positive");
    std::ofstream out(folder / "classification_validation.csv");
    out << "family,sample,link,expected,actual,lambda,curvature,fd_curvature,admissibility_error\n";
    std::ofstream exceptions(folder / "classification_exceptions.csv");
    exceptions << "family,sample,expected,actual,curvature";
    for (const auto& name : robot->jointNames()) exceptions << ',' << name;
    exceptions << '\n';
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> noise(-1,1);
    int checked = 0, wrong = 0, missed = 0;
    double max_fd_error = 0, max_projection_error = 0;
    for (const std::string family : {"knee_r","knee_l","elbow_r","elbow_l","shoulder_r","shoulder_l","torso"}) {
        Rajagopal::Hierarchy hierarchy(robot);
        for (int sample = 0; sample < samples; ++sample) {
            VectorXd q = neutral(robot);
            q(robot->jointIndex("pelvis_tx")) = 0.2 * noise(rng);
            q(robot->jointIndex("pelvis_tilt")) = 0.2 * noise(rng);
            q(robot->jointIndex("pelvis_list")) = 0.2 * noise(rng);
            q(robot->jointIndex("pelvis_rotation")) = 0.2 * noise(rng);
            q(robot->jointIndex("lumbar_extension")) = 0.1 * noise(rng);
            q(robot->jointIndex("lumbar_rotation")) = 0.1 * noise(rng);
            for (const std::string side : {"r","l"}) {
                q(robot->jointIndex("arm_flex_"+side)) = 0.1 * noise(rng);
                q(robot->jointIndex("arm_add_"+side)) += 0.1 * noise(rng);
                q(robot->jointIndex("pro_sup_"+side)) += 0.1 * noise(rng);
                q(robot->jointIndex("hip_flexion_"+side)) = 0.1 * noise(rng);
                q(robot->jointIndex("hip_adduction_"+side)) = 0.1 * noise(rng);
            }
            const std::string side = family.substr(family.size()-1);
            int focus = side == "r" ? 4 : 5, expected = 1;
            if (family.find("knee") == 0) {
                focus = side == "r" ? 2 : 3;
                q(robot->jointIndex("knee_angle_"+side)) = 0.04 + 0.14*(1+noise(rng))/2;
            } else if (family.find("elbow") == 0) {
                q(robot->jointIndex("elbow_flex_"+side)) = 0.06 + 0.15*(1+noise(rng))/2;
            } else if (family.find("shoulder") == 0) {
                q(robot->jointIndex("arm_add_"+side)) = -M_PI/2 + 0.025*noise(rng);
                expected = 2;
            } else {
                focus = 1; expected = 2;
                q(robot->jointIndex("lumbar_bending")) = (sample % 2 ? 1 : -1) * (M_PI/2 - 0.002 - 0.003*(1+noise(rng))/2);
            }
            setState(robot,q); hierarchy.update();
            const auto& task = hierarchy.tasks[focus];
            const auto singularities = task.handler->getActiveSingularities();
            if (singularities.empty()) ++missed;
            for (const auto& singularity : singularities) {
                double c = curvature(robot,task.link,singularity.u,singularity.v);
                constexpr double eps = 1e-5;
                robot->setQ(q + eps*singularity.v); robot->updateKinematics();
                MatrixXd plus = robot->JWorldFrame(task.link);
                robot->setQ(q - eps*singularity.v); robot->updateKinematics();
                MatrixXd minus = robot->JWorldFrame(task.link);
                robot->setQ(q); robot->updateKinematics();
                double fd = std::abs(singularity.u.dot((plus-minus)*singularity.v/(2*eps)));
                double admissibility = (task.Nprec*singularity.v-singularity.v).norm();
                max_fd_error = std::max(max_fd_error,std::abs(c-fd));
                max_projection_error = std::max(max_projection_error,admissibility);
                ++checked; wrong += singularity.type != expected;
                if (singularity.type != expected) {
                    exceptions << family << ',' << sample << ',' << expected << ',' << singularity.type << ',' << c;
                    for (int j = 0; j < q.size(); ++j) exceptions << ',' << std::setprecision(12) << q(j);
                    exceptions << '\n';
                }
                out << family << ',' << sample << ',' << task.link << ',' << expected << ',' << singularity.type << ',' << singularity.lambda << ',' << c << ',' << fd << ',' << admissibility << '\n';
            }
        }
    }
    std::ofstream summary(folder / "classification_summary.json");
    summary << std::setprecision(12) << "{\n  \"seed\": " << seed << ",\n  \"samples_per_family\": " << samples
        << ",\n  \"checked\": " << checked << ",\n  \"wrong\": " << wrong << ",\n  \"missed\": " << missed
        << ",\n  \"accuracy\": " << 1.0-double(wrong)/checked
        << ",\n  \"max_curvature_finite_difference_error\": " << max_fd_error
        << ",\n  \"max_admissibility_error\": " << max_projection_error << "\n}\n";
    std::cout << "Classification checked=" << checked << " wrong=" << wrong << " missed=" << missed << " max_fd_error=" << max_fd_error << " max_projection_error=" << max_projection_error << std::endl;
    if (wrong > 0.01*checked || missed || max_fd_error > 1e-6 || max_projection_error > 1e-6)
        throw std::runtime_error("Classification validation failed");
}

void simulate(const Robot& robot, const std::string& scenario, int cycles) {
    auto reference = std::make_shared<SaiModel::SaiModel>((folder / "Rajagopal2015.urdf").string(), false);
    VectorXd start = neutral(robot), finish = start;
    const std::string side = scenario.size()>2 && scenario.substr(scenario.size()-2)=="_l" ? "l" : "r";
    const std::string family = scenario.substr(0,scenario.find('_'));
    if (family != "knee" && family != "elbow" && family != "shoulder" && family != "torso")
        throw std::invalid_argument("Unknown simulation scenario");
    if (cycles < 1 || cycles > 10) throw std::invalid_argument("Cycles must be in [1,10]");
    int focus = side == "r" ? 4 : 5;
    std::string joint = "elbow_flex_"+side;
    double near = 0.13;
    if (family == "knee") { joint = "knee_angle_"+side; near = 0.014; focus = side == "r" ? 2 : 3; }
    else if (family == "shoulder") { joint = "arm_add_"+side; near = -M_PI / 2; }
    else if (family == "torso") { joint = "lumbar_bending"; start(robot->jointIndex(joint)) = 1.3; near = M_PI / 2 - 1e-4; focus = 1; }
    const int index = robot->jointIndex(joint);
    finish = start; finish(index) = near;
    setState(robot, start);
    Rajagopal::Hierarchy hierarchy(robot);
    std::ofstream out(folder / ("trajectory_" + scenario + ".csv"));
    out << "time,q,goal_q,lambda,type1,type2,position_error,orientation_error,pelvis_error,max_speed,max_torque,torque_step,elbow_r,arm_add_r,lumbar_bending,classification_curvature\n";
    VectorXd q = start, dq = VectorXd::Zero(robot->dof()), previous = dq;
    std::string speed_joint, violation_joint;
    double peak_speed = 0, peak_torque = 0, peak_step = 0, peak_pelvis = 0;
    int count1 = 0, count2 = 0;
    double max_limit_violation = 0, max_velocity_ratio = 0, peak_position_error = 0, peak_orientation_error = 0;
    const auto limits = robot->jointLimits();
    constexpr double dt = 0.001;
    for (int step = 0; step <= 14000*cycles; ++step) {
        double t = step * dt;
        auto smooth = [](double x) { x = std::clamp(x, 0.0, 1.0); return x*x*x*(10+x*(-15+6*x)); };
        double phase = std::fmod(t,14.0);
        double blend = phase < 7 ? smooth((phase-1)/4) : 1-smooth((phase-7)/4);
        VectorXd target_q = start + blend * (finish - start);
        target_q(robot->jointIndex("pelvis_tx")) = 0.025 * std::sin(0.5*t);
        target_q(robot->jointIndex("pelvis_rotation")) = 0.03 * std::sin(0.5*t);
        setState(reference, target_q);
        std::vector<Rajagopal::Target> targets;
        for (const auto& link : links) targets.push_back({reference->positionInWorld(link),reference->rotationInWorld(link)});
        robot->setQ(q); robot->setDq(dq); robot->updateModel(true);
        hierarchy.update();
        VectorXd tau = hierarchy.torques(targets);
        peak_position_error = std::max(peak_position_error,hierarchy.tasks[focus].error.head<3>().norm());
        peak_orientation_error = std::max(peak_orientation_error,hierarchy.tasks[focus].error.tail<3>().norm());
        if (!tau.allFinite() || !q.allFinite() || dq.norm() > 1000)
            throw std::runtime_error("Non-finite or divergent trajectory: " + scenario + " t=" + std::to_string(t));
        VectorXd ddq = robot->MRegInv() * tau;
        dq += dt * ddq; q += dt * dq;
        for (int j = 0; j < q.size(); ++j) {
            double violation = std::max(limits[j].position_lower-q(j), q(j)-limits[j].position_upper);
            if (violation > max_limit_violation) { max_limit_violation = violation; violation_joint = robot->jointName(j); }
            max_velocity_ratio = std::max(max_velocity_ratio,std::abs(dq(j))/limits[j].velocity);
        }
        double speed = dq.cwiseAbs().maxCoeff(), torque = tau.cwiseAbs().maxCoeff(), jump = (tau-previous).cwiseAbs().maxCoeff();
        if (speed > peak_speed) { Eigen::Index j; dq.cwiseAbs().maxCoeff(&j); speed_joint = robot->jointName(j); }
        peak_speed = std::max(peak_speed,speed); peak_torque = std::max(peak_torque,torque); peak_step = std::max(peak_step,jump);
        peak_pelvis = std::max(peak_pelvis,hierarchy.tasks[0].error.head<3>().norm());
        const auto& h = *hierarchy.tasks[focus].handler;
        int n1 = 0,n2 = 0;
        for (const auto& singularity : h.getActiveSingularities()) { n1 += singularity.type == 1; n2 += singularity.type == 2; }
        count1 += n1; count2 += n2;
        if (step % 10 == 0) {
            const auto& error = hierarchy.tasks[focus].error;
            out << std::setprecision(10) << t << ',' << q(index) << ',' << target_q(index) << ',' << h.getSingularEigenValues()(hierarchy.tasks[focus].rank-1)
                << ',' << n1 << ',' << n2 << ',' << error.head<3>().norm() << ',' << error.tail<3>().norm() << ',' << hierarchy.tasks[0].error.head<3>().norm()
                << ',' << speed << ',' << torque << ',' << jump
                << ',' << q(robot->jointIndex("elbow_flex_r")) << ',' << q(robot->jointIndex("arm_add_r")) << ',' << q(robot->jointIndex("lumbar_bending"));
            double c = 0;
            for (const auto& singularity : h.getActiveSingularities()) {
                c = std::max(c,curvature(robot,hierarchy.tasks[focus].link,singularity.u,singularity.v));
            }
            out << ',' << c << '\n';
        }
        previous = tau;
    }
    const auto& task = hierarchy.tasks[focus];
    const double final_position_error = task.error.head<3>().norm();
    const double final_orientation_error = task.error.tail<3>().norm();
    const bool passed = task.transitions >= 2*cycles && !task.handler->getSingularityStatus()
        && final_position_error < 0.006 && final_orientation_error < 0.006
        && max_limit_violation < 1e-5 && max_velocity_ratio < 1.0 && peak_step < 1.0
        && (family == "knee" || family == "elbow" ? count1 > 0 : count2 > 0);
    std::ofstream summary(folder / ("trajectory_"+scenario+"_summary.json"));
    summary << std::setprecision(12)
        << "{\n  \"scenario\": \"" << scenario << "\",\n  \"cycles\": " << cycles
        << ",\n  \"passed\": " << (passed ? "true" : "false")
        << ",\n  \"max_joint_speed\": " << peak_speed << ",\n  \"max_generalized_torque\": " << peak_torque
        << ",\n  \"max_torque_step_1ms\": " << peak_step << ",\n  \"max_pelvis_position_error\": " << peak_pelvis
        << ",\n  \"type1_steps\": " << count1 << ",\n  \"type2_steps\": " << count2
        << ",\n  \"transitions\": " << task.transitions
        << ",\n  \"max_joint_limit_violation\": " << max_limit_violation
        << ",\n  \"max_joint_velocity_limit_ratio\": " << max_velocity_ratio
        << ",\n  \"max_position_error\": " << peak_position_error
        << ",\n  \"max_orientation_error\": " << peak_orientation_error
        << ",\n  \"final_position_error\": " << final_position_error
        << ",\n  \"final_orientation_error\": " << final_orientation_error << "\n}\n";
    std::cout << scenario << " speed=" << peak_speed << " torque=" << peak_torque << " step=" << peak_step << " pelvis=" << peak_pelvis << " type1=" << count1 << " type2=" << count2
              << " speed_joint=" << speed_joint << " violation_joint=" << violation_joint << " limit_violation=" << max_limit_violation << " velocity_ratio=" << max_velocity_ratio << " transitions=" << hierarchy.tasks[focus].transitions << " final_error=" << hierarchy.tasks[focus].error.norm() << std::endl;
    if (!passed) throw std::runtime_error("Trajectory acceptance checks failed: "+scenario);
}

int main(int argc, char** argv) {
    try {
        auto robot = std::make_shared<SaiModel::SaiModel>((folder / "Rajagopal2015.urdf").string(), false);
        std::cout << "Rajagopal: " << robot->dof() << " DoF, regularized mass matrix" << std::endl;
        if (argc > 1 && std::string(argv[1]) == "scan") scan(robot);
        else if (argc > 1 && std::string(argv[1]) == "validate") validateClassification(robot, argc > 2 ? std::stoi(argv[2]) : 982016, argc > 3 ? std::stoi(argv[3]) : 100);
        else if (argc > 1 && std::string(argv[1]) == "simulate") simulate(robot, argc > 2 ? argv[2] : "knee", argc > 3 ? std::stoi(argv[3]) : 2);
        else if (argc > 1 && std::string(argv[1]) == "sweep") sweep(robot);
        else { std::cout << "Usage: tune_rajagopal scan|sweep|validate [seed samples]|simulate [knee|elbow|shoulder|torso|knee_l|elbow_l|shoulder_l] [cycles]\n"; return argc > 1 ? 1 : 0; }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
