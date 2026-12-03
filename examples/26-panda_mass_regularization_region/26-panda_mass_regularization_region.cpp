/*
 * Panda arm example that starts in a region where the raw mass matrix condition
 * number exceeds SaiModel's default regularization threshold. Two Panda arms run
 * the same MotionForceTask plus nullspace posture task: one updates the model
 * with mass matrix inverse conditioning, and the other runs without it.
 */

#include <math.h>
#include <signal.h>

#include <array>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "SaiGraphics.h"
#include "SaiModel.h"
#include "SaiSimulation.h"
#include "tasks/JointTask.h"
#include "tasks/MotionForceTask.h"
#include "timer/LoopTimer.h"

bool fSimulationRunning = false;
void sighandler(int) { fSimulationRunning = false; }

using namespace std;
using namespace Eigen;

const string world_file = "${EXAMPLE_26_FOLDER}/world.urdf";
const string robot_file =
	"${SAI_MODEL_URDF_FOLDER}/panda/panda_arm_sphere.urdf";

constexpr size_t kNumRobots = 2;
constexpr double kDefaultMassConditionThreshold = 100.0;
constexpr double kHighConditionTarget = 100.0;

struct RobotConfig {
	string robot_name;
	bool regularize_inertia;
	string log_prefix;
};

const array<RobotConfig, kNumRobots> kRobotConfigs = {{
	{"PANDA_REGULARIZED", true, "regularized"},
	{"PANDA_UNREGULARIZED", false, "unregularized"},
}};

struct RobotSharedState {
	VectorXd ui_torques;
	VectorXd control_torques;
	VectorXd display_q;
};

struct RobotTaskRuntime {
	shared_ptr<SaiPrimitives::MotionForceTask> motion_force_task;
	shared_ptr<SaiPrimitives::JointTask> posture_task;
	Vector3d initial_position;
	VectorXd initial_q;
};

array<RobotSharedState, kNumRobots> robot_states;
mutex mutex_torques;

VectorXd highConditionPandaConfiguration(const int dof);
VectorXd eigenvaluesAscending(const MatrixXd& matrix);
double conditionNumber(const MatrixXd& matrix);
void updateRobotModel(shared_ptr<SaiModel::SaiModel> robot,
					  shared_ptr<SaiSimulation::SaiSimulation> sim,
					  const RobotConfig& config);
RobotTaskRuntime createTaskRuntime(shared_ptr<SaiModel::SaiModel> robot);
Vector3d trajectoryOffset(const double time);
Vector3d trajectoryVelocity(const double time);
Vector3d trajectoryAcceleration(const double time);
void control(array<shared_ptr<SaiModel::SaiModel>, kNumRobots> robots,
			 shared_ptr<SaiSimulation::SaiSimulation> sim);
void simulation(shared_ptr<SaiSimulation::SaiSimulation> sim);

int main(int, char**) {
	SaiModel::URDF_FOLDERS["EXAMPLE_26_FOLDER"] =
		string(EXAMPLES_FOLDER) + "/26-panda_mass_regularization_region";
	cout << "Loading URDF world model file: "
		 << SaiModel::ReplaceUrdfPathPrefix(world_file) << endl;
	cout << "Mass regularization threshold: "
		 << kDefaultMassConditionThreshold << endl;
	cout << "Initial raw condition target: above "
		 << kHighConditionTarget << endl;

	signal(SIGABRT, &sighandler);
	signal(SIGTERM, &sighandler);
	signal(SIGINT, &sighandler);

	auto graphics = make_shared<SaiGraphics::SaiGraphics>(world_file);
	auto sim = make_shared<SaiSimulation::SaiSimulation>(world_file);

	array<shared_ptr<SaiModel::SaiModel>, kNumRobots> robots;
	for (size_t robot_index = 0; robot_index < kNumRobots; ++robot_index) {
		const RobotConfig& config = kRobotConfigs[robot_index];
		robots[robot_index] = make_shared<SaiModel::SaiModel>(robot_file, false);
		robots[robot_index]->setTRobotBase(
			sim->getRobotBaseTransform(config.robot_name));

		const VectorXd initial_q =
			highConditionPandaConfiguration(robots[robot_index]->dof());
		const VectorXd initial_dq =
			VectorXd::Zero(robots[robot_index]->dof());
		sim->setJointPositions(config.robot_name, initial_q);
		sim->setJointVelocities(config.robot_name, initial_dq);
		updateRobotModel(robots[robot_index], sim, config);

		robot_states[robot_index].ui_torques =
			VectorXd::Zero(robots[robot_index]->dof());
		robot_states[robot_index].control_torques =
			VectorXd::Zero(robots[robot_index]->dof());
		robot_states[robot_index].display_q = robots[robot_index]->q();

		const double initial_raw_condition =
			conditionNumber(robots[robot_index]->M());
		cout << config.robot_name << " initial q: "
			 << initial_q.transpose() << endl;
		cout << config.robot_name
			 << " initial raw mass condition number: "
			 << initial_raw_condition << endl;
		if (config.regularize_inertia) {
			cout << config.robot_name
				 << " initial conditioned mass condition number: "
				 << conditionNumber(robots[robot_index]->MReg()) << endl;
		}
		cout << config.robot_name
			 << " initial mass matrix is above default threshold: "
			 << (initial_raw_condition > kDefaultMassConditionThreshold ?
					 "true" :
					 "false")
			 << endl;
		cout << config.robot_name
			 << " initial mass matrix is above high-condition target: "
			 << (initial_raw_condition > kHighConditionTarget ? "true" :
																"false")
			 << endl;

		graphics->addUIForceInteraction(config.robot_name);
	}

	fSimulationRunning = true;
	thread sim_thread(simulation, sim);
	thread ctrl_thread(control, robots, sim);

	while (graphics->isWindowOpen()) {
		array<VectorXd, kNumRobots> display_qs;
		{
			lock_guard<mutex> lock(mutex_torques);
			for (size_t robot_index = 0; robot_index < kNumRobots;
				 ++robot_index) {
				display_qs[robot_index] =
					robot_states[robot_index].display_q;
				robot_states[robot_index].ui_torques =
					graphics->getUITorques(
						kRobotConfigs[robot_index].robot_name);
			}
		}

		for (size_t robot_index = 0; robot_index < kNumRobots; ++robot_index) {
			const RobotConfig& config = kRobotConfigs[robot_index];
			graphics->updateRobotGraphics(
				config.robot_name,
				display_qs[robot_index]);
		}
		graphics->renderGraphicsWorld();
	}

	fSimulationRunning = false;
	sim_thread.join();
	ctrl_thread.join();

	return 0;
}

//------------------------------------------------------------------------------
void control(array<shared_ptr<SaiModel::SaiModel>, kNumRobots> robots,
			 shared_ptr<SaiSimulation::SaiSimulation> sim) {
	array<RobotTaskRuntime, kNumRobots> runtimes;
	for (size_t robot_index = 0; robot_index < kNumRobots; ++robot_index) {
		updateRobotModel(
			robots[robot_index],
			sim,
			kRobotConfigs[robot_index]);
		runtimes[robot_index] = createTaskRuntime(robots[robot_index]);
	}

	const string log_path =
		string(EXAMPLES_FOLDER) +
		"/26-panda_mass_regularization_region/mass_condition_tracking.csv";
	ofstream trajectory_log(log_path);
	if (!trajectory_log.is_open()) {
		throw runtime_error("Failed to open trajectory log: " + log_path);
	}
	trajectory_log << "time";
	for (const RobotConfig& config : kRobotConfigs) {
		trajectory_log
			<< "," << config.log_prefix << "_raw_condition"
			<< "," << config.log_prefix << "_effective_condition"
			<< "," << config.log_prefix << "_above_default_threshold"
			<< "," << config.log_prefix << "_above_high_condition_target"
			<< "," << config.log_prefix << "_raw_lambda_min"
			<< "," << config.log_prefix << "_raw_lambda_max"
			<< "," << config.log_prefix << "_goal_x"
			<< "," << config.log_prefix << "_goal_y"
			<< "," << config.log_prefix << "_goal_z"
			<< "," << config.log_prefix << "_current_x"
			<< "," << config.log_prefix << "_current_y"
			<< "," << config.log_prefix << "_current_z"
			<< "," << config.log_prefix << "_error_norm"
			<< "," << config.log_prefix << "_posture_error";
	}
	trajectory_log << "\n";

	for (size_t robot_index = 0; robot_index < kNumRobots; ++robot_index) {
		cout << kRobotConfigs[robot_index].robot_name
			 << " initial end-effector position: "
			 << runtimes[robot_index].initial_position.transpose() << endl;
	}
	cout << "Tracking matching trajectories around the high-condition region."
		 << endl;
	cout << "Logging mass condition and tracking data to: " << log_path
		 << endl;

	const double control_freq = 1000.0;
	SaiCommon::LoopTimer timer(control_freq, 1e6);

	while (fSimulationRunning) {
		timer.waitForNextLoop();
		const double time = timer.elapsedSimTime();

		array<double, kNumRobots> raw_conditions;
		array<double, kNumRobots> effective_conditions;
		array<double, kNumRobots> position_errors;
		array<double, kNumRobots> posture_errors;
		array<bool, kNumRobots> above_thresholds;
		array<bool, kNumRobots> above_high_condition_targets;
		array<Vector2d, kNumRobots> raw_eigenvalue_bounds;
		array<Vector3d, kNumRobots> goal_positions;
		array<Vector3d, kNumRobots> current_positions;

		const Vector3d offset = trajectoryOffset(time);
		const Vector3d velocity = trajectoryVelocity(time);
		const Vector3d acceleration = trajectoryAcceleration(time);

		for (size_t robot_index = 0; robot_index < kNumRobots; ++robot_index) {
			const RobotConfig& config = kRobotConfigs[robot_index];
			RobotTaskRuntime& runtime = runtimes[robot_index];
			shared_ptr<SaiModel::SaiModel> robot = robots[robot_index];

			updateRobotModel(robot, sim, config);
			runtime.motion_force_task->updateTaskModel(
				MatrixXd::Identity(robot->dof(), robot->dof()));
			runtime.posture_task->updateTaskModel(
				runtime.motion_force_task->getTaskAndPreviousNullspace());

			goal_positions[robot_index] = runtime.initial_position + offset;
			runtime.motion_force_task->setGoalPosition(
				goal_positions[robot_index]);
			runtime.motion_force_task->setGoalLinearVelocity(velocity);
			runtime.motion_force_task->setGoalLinearAcceleration(acceleration);

			current_positions[robot_index] =
				robot->positionInWorld("end-effector", Vector3d(0.0, 0.0, 0.07));
			position_errors[robot_index] =
				(goal_positions[robot_index] -
				 current_positions[robot_index]).norm();
			posture_errors[robot_index] =
				(runtime.initial_q - robot->q()).norm();

			const VectorXd raw_eigenvalues = eigenvaluesAscending(robot->M());
			raw_eigenvalue_bounds[robot_index] =
				Vector2d(raw_eigenvalues[0],
						 raw_eigenvalues[raw_eigenvalues.size() - 1]);
			raw_conditions[robot_index] = conditionNumber(robot->M());
			effective_conditions[robot_index] =
				config.regularize_inertia ? conditionNumber(robot->MReg()) :
											raw_conditions[robot_index];
			above_thresholds[robot_index] =
				raw_conditions[robot_index] > kDefaultMassConditionThreshold;
			above_high_condition_targets[robot_index] =
				raw_conditions[robot_index] > kHighConditionTarget;

			const VectorXd motion_torques =
				runtime.motion_force_task->computeTorques();
			const VectorXd control_torques =
				motion_torques +
				runtime.posture_task->computeTorques(motion_torques);

			{
				lock_guard<mutex> lock(mutex_torques);
				robot_states[robot_index].control_torques = control_torques;
				robot_states[robot_index].display_q = robot->q();
			}
		}

		trajectory_log << time;
		for (size_t robot_index = 0; robot_index < kNumRobots; ++robot_index) {
			trajectory_log
				<< "," << raw_conditions[robot_index]
				<< "," << effective_conditions[robot_index]
				<< "," << (above_thresholds[robot_index] ? 1 : 0)
				<< "," << (above_high_condition_targets[robot_index] ? 1 : 0)
				<< "," << raw_eigenvalue_bounds[robot_index].x()
				<< "," << raw_eigenvalue_bounds[robot_index].y()
				<< "," << goal_positions[robot_index].x()
				<< "," << goal_positions[robot_index].y()
				<< "," << goal_positions[robot_index].z()
				<< "," << current_positions[robot_index].x()
				<< "," << current_positions[robot_index].y()
				<< "," << current_positions[robot_index].z()
				<< "," << position_errors[robot_index]
				<< "," << posture_errors[robot_index];
		}
		trajectory_log << "\n";

		if (timer.elapsedCycles() % 500 == 0) {
			cout << "time: " << time << endl;
			for (size_t robot_index = 0; robot_index < kNumRobots;
				 ++robot_index) {
				const RobotConfig& config = kRobotConfigs[robot_index];
				cout << config.robot_name
					 << " raw mass condition number: "
					 << raw_conditions[robot_index] << endl;
				cout << config.robot_name
					 << " effective mass condition number: "
					 << effective_conditions[robot_index] << endl;
				cout << config.robot_name
					 << " above default threshold: "
					 << (above_thresholds[robot_index] ? "true" : "false")
					 << endl;
				cout << config.robot_name
					 << " above high-condition target: "
					 << (above_high_condition_targets[robot_index] ? "true" :
																	"false")
					 << endl;
				cout << config.robot_name
					 << " position error: "
					 << position_errors[robot_index] << endl;
				cout << config.robot_name
					 << " posture error: "
					 << posture_errors[robot_index] << endl;
			}
			cout << endl;
		}
	}

	trajectory_log.close();
	timer.stop();
	cout << "\nControl loop timer stats:\n";
	timer.printInfoPostRun();
}

//------------------------------------------------------------------------------
void simulation(shared_ptr<SaiSimulation::SaiSimulation> sim) {
	fSimulationRunning = true;

	const double sim_freq = 2000.0;
	SaiCommon::LoopTimer timer(sim_freq);

	sim->setTimestep(1.0 / sim_freq);

	while (fSimulationRunning) {
		timer.waitForNextLoop();
		{
			lock_guard<mutex> lock(mutex_torques);
			for (size_t robot_index = 0; robot_index < kNumRobots;
				 ++robot_index) {
				sim->setJointTorques(
					kRobotConfigs[robot_index].robot_name,
					robot_states[robot_index].control_torques +
						robot_states[robot_index].ui_torques);
			}
		}
		sim->integrate();
	}

	timer.stop();
	cout << "\nSimulation loop timer stats:\n";
	timer.printInfoPostRun();
}

void updateRobotModel(shared_ptr<SaiModel::SaiModel> robot,
					  shared_ptr<SaiSimulation::SaiSimulation> sim,
					  const RobotConfig& config) {
	robot->setQ(sim->getJointPositions(config.robot_name));
	robot->setDq(sim->getJointVelocities(config.robot_name));
	robot->updateModel(
		config.regularize_inertia,
		kDefaultMassConditionThreshold);
}

RobotTaskRuntime createTaskRuntime(shared_ptr<SaiModel::SaiModel> robot) {
	const string link_name = "end-effector";
	const Vector3d pos_in_link(0.0, 0.0, 0.07);
	const Affine3d compliant_frame = Affine3d(Translation3d(pos_in_link));

	vector<Vector3d> controlled_directions_translation = {
		Vector3d::UnitX(), Vector3d::UnitY(), Vector3d::UnitZ()};
	vector<Vector3d> controlled_directions_rotation;

	RobotTaskRuntime runtime;
	runtime.motion_force_task = make_shared<SaiPrimitives::MotionForceTask>(
		robot, link_name, controlled_directions_translation,
		controlled_directions_rotation, compliant_frame);
	runtime.motion_force_task->disableInternalOtg();
	runtime.motion_force_task->disableVelocitySaturation();
	runtime.motion_force_task->setDynamicDecouplingType(
		SaiPrimitives::FULL_DYNAMIC_DECOUPLING);
	runtime.motion_force_task->setPosControlGains(90.0, 18.0);

	runtime.initial_position =
		robot->positionInWorld(link_name, pos_in_link);
	runtime.initial_q = robot->q();

	runtime.posture_task = make_shared<SaiPrimitives::JointTask>(robot);
	runtime.posture_task->disableInternalOtg();
	runtime.posture_task->setDynamicDecouplingType(
		SaiPrimitives::FULL_DYNAMIC_DECOUPLING);
	runtime.posture_task->setGains(45.0, 12.0);
	runtime.posture_task->setGoalPosition(runtime.initial_q);

	return runtime;
}

Vector3d trajectoryOffset(const double time) {
	const double xy_radius = 0.035;
	const double z_amplitude = 0.02;
	const double trajectory_frequency = 0.15;
	const double omega = 2.0 * M_PI * trajectory_frequency;
	const double angle = omega * time;
	return Vector3d(
		xy_radius * (cos(angle) - 1.0),
		xy_radius * sin(angle),
		z_amplitude * sin(0.5 * angle));
}

Vector3d trajectoryVelocity(const double time) {
	const double xy_radius = 0.035;
	const double z_amplitude = 0.02;
	const double trajectory_frequency = 0.15;
	const double omega = 2.0 * M_PI * trajectory_frequency;
	const double angle = omega * time;
	return Vector3d(
		-xy_radius * omega * sin(angle),
		xy_radius * omega * cos(angle),
		0.5 * z_amplitude * omega * cos(0.5 * angle));
}

Vector3d trajectoryAcceleration(const double time) {
	const double xy_radius = 0.035;
	const double z_amplitude = 0.02;
	const double trajectory_frequency = 0.15;
	const double omega = 2.0 * M_PI * trajectory_frequency;
	const double angle = omega * time;
	return Vector3d(
		-xy_radius * omega * omega * cos(angle),
		-xy_radius * omega * omega * sin(angle),
		-0.25 * z_amplitude * omega * omega * sin(0.5 * angle));
}

VectorXd highConditionPandaConfiguration(const int dof) {
	if (dof != 7) {
		throw runtime_error(
			"highConditionPandaConfiguration expects the 7-dof Panda arm model");
	}

	VectorXd q(dof);
	q << 2.15132, -1.57525, 1.58838, -0.540243, 0.0185311, 2.98171,
		-1.57523;
	return q;
}

VectorXd eigenvaluesAscending(const MatrixXd& matrix) {
	SelfAdjointEigenSolver<MatrixXd> solver(matrix);
	if (solver.info() != Success) {
		throw runtime_error("Failed to compute mass matrix eigenvalues");
	}
	return solver.eigenvalues();
}

double conditionNumber(const MatrixXd& matrix) {
	const VectorXd eigenvalues = eigenvaluesAscending(matrix);
	const double lambda_min = eigenvalues[0];
	const double lambda_max = eigenvalues[eigenvalues.size() - 1];
	if (lambda_min <= numeric_limits<double>::epsilon()) {
		return numeric_limits<double>::infinity();
	}
	return lambda_max / lambda_min;
}
