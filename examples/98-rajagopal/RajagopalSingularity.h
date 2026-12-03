#pragma once

#include "tasks/SingularityHandler.h"
#include <array>
#include <memory>
#include <string>
#include <vector>

namespace Rajagopal {
using namespace Eigen;
using Robot = std::shared_ptr<SaiModel::SaiModel>;

struct Parameters {
    double bound = 0.02;
    double type1_tolerance = 0.02;
    double shoulder_type1_tolerance = 0.035;
    double approach_velocity = 0.35;
    double retract_velocity = 0.6;
    double type2_velocity = 0.5;
    double damping = 20;
    double ramp = 2;
    double transition_fraction = 0.5;

    void apply(SaiPrimitives::SingularityHandler& handler) const {
        for (double value : {bound, type1_tolerance, shoulder_type1_tolerance,
                approach_velocity, retract_velocity, type2_velocity, damping, ramp}) {
            if (!std::isfinite(value) || value <= 0)
                throw std::invalid_argument("Singularity parameters must be finite and positive");
        }
        if (!std::isfinite(transition_fraction) || transition_fraction < 0 || transition_fraction >= 1)
            throw std::invalid_argument("Transition fraction must be in [0,1)");
        handler.setDynamicDecouplingType(SaiPrimitives::BOUNDED_CONDITION_NUMBER);
        handler.enableSingularityHandling();
        handler.handleAllSingularitiesAsTypeOne(false);
        handler.setSingularityHandlingBound(bound);
        handler.setType1Tol(type1_tolerance);
        handler.setSingularityHandlingGains(damping, damping);
        handler.setTypeOneParameters(approach_velocity, retract_velocity, M_PI / 180);
        handler.setType2Velocity(type2_velocity);
        handler.setType1RampFactor(ramp);
        handler.setType2RampFactor(ramp);
        handler.setType1AlignmentFactor(5);
    }
};

inline constexpr std::array<const char*, 10> link_names = {
    "pelvis", "torso", "calcn_r", "calcn_l", "hand_r", "hand_l",
    "tibia_r", "tibia_l", "ulna_r", "ulna_l"};
// Generic attainable ranks in this strict hierarchy, not instantaneous ranks.
// Keeping these fixed preserves genuine configuration-dependent rank losses.
inline constexpr std::array<int, 10> ranks = {6, 3, 6, 6, 6, 6, 0, 0, 1, 1};

inline bool poseTask(int index) { return index == 0 || (index >= 2 && index <= 5); }

inline Parameters parameters(int index) {
    Parameters p;
    if (index == 0) p.bound = 0.005;
    if (index == 1) { p.bound = 0.01; p.type1_tolerance = 0.1; p.type2_velocity = 0.15; }
    if (index == 4 || index == 5) {
        p.type1_tolerance = 0.014;
        p.bound = 0.04;
        p.type2_velocity = 0.3;
    }
    if (index >= 8) p.bound = 0.5;
    return p;
}

struct Target {
    Vector3d position;
    Matrix3d orientation;
};

// A small rank-aware integration of the existing SingularityHandler. It retains
// all requested task errors, but does not classify priority-blocked directions.
class Hierarchy {
public:
    struct Task {
        std::string link;
        int rank;
        bool pose;
        Parameters tuning;
        std::unique_ptr<SaiPrimitives::SingularityHandler> handler;
        MatrixXd J, Jp, Nprec;
        VectorXd error = VectorXd::Zero(6);
        VectorXd torque;
        bool blocked = false;
        int transitions = 0;
        bool was_singular = false;
    };

    explicit Hierarchy(Robot robot) : robot_(std::move(robot)), posture_goal_(robot_->q()) {
        for (int i = 0; i < 10; ++i) {
            Task task;
            task.link = link_names[i]; task.rank = ranks[i]; task.pose = poseTask(i);
            task.tuning = parameters(i);
            if (task.rank) {
                task.handler = std::make_unique<SaiPrimitives::SingularityHandler>(
                    robot_, task.link, Affine3d::Identity(), task.rank,
                    robot_->linkDependencyVector(task.link));
                task.tuning.apply(*task.handler);
            }
            tasks.push_back(std::move(task));
        }
    }

    std::vector<Target> targets() const {
        std::vector<Target> result;
        for (const auto& task : tasks)
            result.push_back({robot_->positionInWorld(task.link), robot_->rotationInWorld(task.link)});
        return result;
    }

    void update() {
        MatrixXd N = MatrixXd::Identity(robot_->dof(), robot_->dof());
        for (auto& task : tasks) {
            task.Nprec = N;
            task.J = robot_->JWorldFrame(task.link);
            if (!task.pose) task.J.topRows(3).setZero();
            task.Jp = task.J * N;
            task.blocked = !task.rank || (task.Jp * robot_->MRegInv() * task.Jp.transpose()).norm() < 1e-6;
            if (task.blocked) continue;
            if (task.link == "hand_r" || task.link == "hand_l") {
                const std::string elbow = "elbow_flex_" + task.link.substr(task.link.size()-1);
                // Farther from the elbow fold, shoulder-alignment curvature
                // grows across the finite neighborhood. Use a wider tolerance.
                const double x = std::clamp((robot_->q()(robot_->jointIndex(elbow))-0.35)/0.15, 0.0, 1.0);
                task.handler->setType1Tol(task.tuning.type1_tolerance +
                    x*x*(3-2*x)*(task.tuning.shoulder_type1_tolerance-task.tuning.type1_tolerance));
            }
            task.handler->updateTaskModel(task.Jp, N);
            bool singular = task.handler->getSingularityStatus();
            task.transitions += singular != task.was_singular;
            task.was_singular = singular;
            N = task.handler->getNullspace() * N;
        }
        nullspace_ = N;
    }

    VectorXd torques(const std::vector<Target>& goal) {
        if (goal.size() != tasks.size() || nullspace_.rows() != robot_->dof())
            throw std::invalid_argument("Call update() and supply ten ordered targets before torques()");
        VectorXd total = VectorXd::Zero(robot_->dof());
        for (size_t i = 0; i < tasks.size(); ++i) {
            auto& task = tasks[i];
            task.error.head<3>() = goal[i].position - robot_->positionInWorld(task.link);
            task.error.tail<3>() = -SaiModel::orientationError(goal[i].orientation, robot_->rotationInWorld(task.link));
            if (!task.pose) task.error.head<3>().setZero();
            task.torque = VectorXd::Zero(robot_->dof());
            if (task.blocked) continue;
            VectorXd desired_velocity = 4.0 * task.error;
            const double linear_limit = 0.12, angular_limit = 0.5;
            if (desired_velocity.head<3>().norm() > linear_limit)
                desired_velocity.head<3>() *= linear_limit / desired_velocity.head<3>().norm();
            if (desired_velocity.tail<3>().norm() > angular_limit)
                desired_velocity.tail<3>() *= angular_limit / desired_velocity.tail<3>().norm();
            VectorXd acceleration = 20.0 * (desired_velocity - task.J * robot_->dq());
            // Account for the accelerations already commanded by earlier tasks.
            acceleration -= task.J * robot_->MRegInv() * total;
            task.torque = task.handler->computeTorques(acceleration, VectorXd::Zero(6));
            if (task.rank == 1) {
                // The stock handler bypasses neighborhood handling for rank-one
                // tasks. Fade ulna control as its remaining direction vanishes.
                double x = std::clamp(task.handler->getSingularEigenValues()(0) /
                    task.tuning.bound, 0.0, 1.0);
                task.torque *= x*x*(3.0-2.0*x);
            }
            if (task.handler->getSingularityStatus() && task.tuning.transition_fraction > 0) {
                const double lambda = task.handler->getSingularEigenValues()(task.rank - 1);
                double x = std::clamp((task.tuning.bound - lambda) /
                    (task.tuning.transition_fraction * task.tuning.bound), 0.0, 1.0);
                const double blend = x*x*(3.0 - 2.0*x);
                if (blend < 1.0) {
                    // Only invert the regular task in the outer shell, where
                    // lambda >= (1-transition_fraction)*bound > 0.
                    MatrixXd A = task.Jp * robot_->MRegInv() * task.Jp.transpose();
                    SelfAdjointEigenSolver<MatrixXd> eig(0.5 * (A + A.transpose()));
                    VectorXd inverse = VectorXd::Zero(6);
                    for (int k = 6-task.rank; k < 6; ++k)
                        inverse(k) = 1.0 / eig.eigenvalues()(k);
                    VectorXd regular = task.Jp.transpose() * eig.eigenvectors() *
                        inverse.asDiagonal() * eig.eigenvectors().transpose() * acceleration;
                    task.torque = blend * task.torque + (1.0-blend) * regular;
                }
            }
            total += task.torque;
        }
        // Hold unused coordinates (notably the two toe joints) without
        // disturbing any of the ten requested tasks.
        VectorXd posture_velocity = (-2.0 * (robot_->q()-posture_goal_)).cwiseMax(-0.3).cwiseMin(0.3);
        total += nullspace_.transpose() * robot_->MReg() * (8.0 * (posture_velocity-robot_->dq()));
        return total;
    }

    std::vector<Task> tasks;
private:
    Robot robot_;
    MatrixXd nullspace_;
    VectorXd posture_goal_;
};
} // namespace Rajagopal
