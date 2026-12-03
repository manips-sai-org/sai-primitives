/*
 * Panda arm with Allegro right hand fingertip pose tracking. Two identical
 * robots run the same index fingertip MotionForceTask plus nullspace posture
 * task: one updates the model with mass matrix inverse conditioning, and the
 * other runs without it.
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

const string world_file = "${EXAMPLE_27_FOLDER}/world.urdf";
const string robot_file =
	"${SAI_MODEL_URDF_FOLDER}/panda/panda_arm_allegro_right.urdf";
const string fingertip_link_name = "index_tip";

constexpr size_t kNumRobots = 2;
constexpr double kMassConditionThreshold = 10000.0;
constexpr double kControlFreq = 1000.0;
constexpr double kSimFreq = 2000.0;

struct RobotConfig {
	string robot_name;
	bool regularize_inertia;
	string log_prefix;
};

const array<RobotConfig, kNumRobots> kRobotConfigs = {{
	{"PANDA_ALLEGRO_REGULARIZED", true, "regularized"},
	{"PANDA_ALLEGRO_UNREGULARIZED", false, "unregularized"},
}};

struct RobotSharedState {
	VectorXd ui_torques;
	VectorXd control_torques;
	VectorXd display_q;
};

struct RobotTaskRuntime {
	shared_ptr<SaiPrimitives::MotionForceTask> fingertip_task;
	shared_ptr<SaiPrimitives::JointTask> posture_task;
	Vector3d initial_position;
	Matrix3d initial_orientation;
	Vector3d orientation_axis_world;
	VectorXd initial_q;
};

array<RobotSharedState, kNumRobots> robot_states;
mutex mutex_torques;

VectorXd initialPandaAllegroConfiguration(const int dof);
VectorXd eigenvaluesAscending(const MatrixXd& matrix);
double conditionNumber(const MatrixXd& matrix);
void updateRobotModel(shared_ptr<SaiModel::SaiModel> robot,
					  shared_ptr<SaiSimulation::SaiSimulation> sim,
					  const RobotConfig& config);
RobotTaskRuntime createTaskRuntime(shared_ptr<SaiModel::SaiModel> robot);
Vector3d trajectoryOffset(const double time);
Vector3d trajectoryVelocity(const double time);
Vector3d trajectoryAcceleration(const double time);
double orientationAngle(const double time);
double orientationAngularVelocity(const double time);
double orientationAngularAcceleration(const double time);
Vector3d rotationToRpy(const Matrix3d& rotation);
void control(array<shared_ptr<SaiModel::SaiModel>, kNumRobots> robots,
			 shared_ptr<SaiSimulation::SaiSimulation> sim);
void simulation(shared_ptr<SaiSimulation::SaiSimulation> sim);

int main(int, char**) {
	SaiModel::URDF_FOLDERS["EXAMPLE_27_FOLDER"] =
		string(EXAMPLES_FOLDER) + "/27-panda_allegro_fingertip_pose_tracking";
	cout << "Loading URDF world model file: "
		 << SaiModel::ReplaceUrdfPathPrefix(world_file) << endl;
	cout << "Mass regularization threshold: "
		 << kMassConditionThreshold << endl;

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
			initialPandaAllegroConfiguration(robots[robot_index]->dof());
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
		cout << config.robot_name << " dof: "
			 << robots[robot_index]->dof() << endl;
		cout << config.robot_name
			 << " initial raw mass condition number: "
			 << initial_raw_condition << endl;
		if (config.regularize_inertia) {
			cout << config.robot_name
				 << " initial conditioned mass condition number: "
				 << conditionNumber(robots[robot_index]->MReg()) << endl;
		}
		cout << config.robot_name
			 << " initial mass matrix is above threshold: "
			 << (initial_raw_condition > kMassConditionThreshold ? "true" :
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
			graphics->updateRobotGraphics(
				kRobotConfigs[robot_index].robot_name,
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
		"/27-panda_allegro_fingertip_pose_tracking/fingertip_pose_tracking.csv";
	ofstream trajectory_log(log_path);
	if (!trajectory_log.is_open()) {
		throw runtime_error("Failed to open trajectory log: " + log_path);
	}
	trajectory_log << "time";
	for (const RobotConfig& config : kRobotConfigs) {
		trajectory_log
			<< "," << config.log_prefix << "_raw_condition"
			<< "," << config.log_prefix << "_effective_condition"
			<< "," << config.log_prefix << "_above_threshold"
			<< "," << config.log_prefix << "_desired_x"
			<< "," << config.log_prefix << "_desired_y"
			<< "," << config.log_prefix << "_desired_z"
			<< "," << config.log_prefix << "_desired_roll"
			<< "," << config.log_prefix << "_desired_pitch"
			<< "," << config.log_prefix << "_desired_yaw"
			<< "," << config.log_prefix << "_current_x"
			<< "," << config.log_prefix << "_current_y"
			<< "," << config.log_prefix << "_current_z"
			<< "," << config.log_prefix << "_current_roll"
			<< "," << config.log_prefix << "_current_pitch"
			<< "," << config.log_prefix << "_current_yaw"
			<< "," << config.log_prefix << "_position_error"
			<< "," << config.log_prefix << "_orientation_error"
			<< "," << config.log_prefix << "_posture_error";
	}
	trajectory_log << "\n";

	for (size_t robot_index = 0; robot_index < kNumRobots; ++robot_index) {
		cout << kRobotConfigs[robot_index].robot_name
			 << " initial fingertip position: "
			 << runtimes[robot_index].initial_position.transpose() << endl;
	}
	cout << "Tracking matching index fingertip pose trajectories." << endl;
	cout << "Logging fingertip pose tracking data to: " << log_path << endl;

	SaiCommon::LoopTimer timer(kControlFreq, 1e6);

	while (fSimulationRunning) {
		timer.waitForNextLoop();
		const double time = timer.elapsedSimTime();

		array<double, kNumRobots> raw_conditions;
		array<double, kNumRobots> effective_conditions;
		array<double, kNumRobots> position_errors;
		array<double, kNumRobots> orientation_errors;
		array<double, kNumRobots> posture_errors;
		array<bool, kNumRobots> above_thresholds;
		array<Vector3d, kNumRobots> desired_positions;
		array<Vector3d, kNumRobots> current_positions;
		array<Vector3d, kNumRobots> desired_rpy;
		array<Vector3d, kNumRobots> current_rpy;

		const Vector3d offset = trajectoryOffset(time);
		const Vector3d velocity = trajectoryVelocity(time);
		const Vector3d acceleration = trajectoryAcceleration(time);

		for (size_t robot_index = 0; robot_index < kNumRobots; ++robot_index) {
			const RobotConfig& config = kRobotConfigs[robot_index];
			RobotTaskRuntime& runtime = runtimes[robot_index];
			shared_ptr<SaiModel::SaiModel> robot = robots[robot_index];

			updateRobotModel(robot, sim, config);
			runtime.fingertip_task->updateTaskModel(
				MatrixXd::Identity(robot->dof(), robot->dof()));
			runtime.posture_task->updateTaskModel(
				runtime.fingertip_task->getTaskAndPreviousNullspace());

			const double angle = orientationAngle(time);
			const Matrix3d desired_orientation =
				AngleAxisd(angle, runtime.orientation_axis_world)
					.toRotationMatrix() *
				runtime.initial_orientation;
			desired_positions[robot_index] = runtime.initial_position + offset;
			desired_rpy[robot_index] = rotationToRpy(desired_orientation);

			runtime.fingertip_task->setGoalPosition(
				desired_positions[robot_index]);
			runtime.fingertip_task->setGoalLinearVelocity(velocity);
			runtime.fingertip_task->setGoalLinearAcceleration(acceleration);
			runtime.fingertip_task->setGoalOrientation(desired_orientation);
			runtime.fingertip_task->setGoalAngularVelocity(
				orientationAngularVelocity(time) *
				runtime.orientation_axis_world);
			runtime.fingertip_task->setGoalAngularAcceleration(
				orientationAngularAcceleration(time) *
				runtime.orientation_axis_world);

			current_positions[robot_index] =
				robot->positionInWorld(fingertip_link_name, Vector3d::Zero());
			current_rpy[robot_index] = rotationToRpy(
				robot->rotationInWorld(
					fingertip_link_name,
					Matrix3d::Identity()));
			position_errors[robot_index] =
				(desired_positions[robot_index] -
				 current_positions[robot_index]).norm();
			posture_errors[robot_index] =
				(runtime.initial_q - robot->q()).norm();
			raw_conditions[robot_index] = conditionNumber(robot->M());
			effective_conditions[robot_index] =
				config.regularize_inertia ? conditionNumber(robot->MReg()) :
											raw_conditions[robot_index];
			above_thresholds[robot_index] =
				raw_conditions[robot_index] > kMassConditionThreshold;

			const VectorXd fingertip_torques =
				runtime.fingertip_task->computeTorques();
			orientation_errors[robot_index] =
				runtime.fingertip_task->getOrientationError().norm();
			const VectorXd control_torques =
				fingertip_torques +
				runtime.posture_task->computeTorques(fingertip_torques);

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
				<< "," << desired_positions[robot_index].x()
				<< "," << desired_positions[robot_index].y()
				<< "," << desired_positions[robot_index].z()
				<< "," << desired_rpy[robot_index].x()
				<< "," << desired_rpy[robot_index].y()
				<< "," << desired_rpy[robot_index].z()
				<< "," << current_positions[robot_index].x()
				<< "," << current_positions[robot_index].y()
				<< "," << current_positions[robot_index].z()
				<< "," << current_rpy[robot_index].x()
				<< "," << current_rpy[robot_index].y()
				<< "," << current_rpy[robot_index].z()
				<< "," << position_errors[robot_index]
				<< "," << orientation_errors[robot_index]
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
					 << " position error: "
					 << position_errors[robot_index] << endl;
				cout << config.robot_name
					 << " orientation error: "
					 << orientation_errors[robot_index] << endl;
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

	SaiCommon::LoopTimer timer(kSimFreq);
	sim->setTimestep(1.0 / kSimFreq);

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
		kMassConditionThreshold);
}

RobotTaskRuntime createTaskRuntime(shared_ptr<SaiModel::SaiModel> robot) {
	const Affine3d compliant_frame = Affine3d::Identity();

	RobotTaskRuntime runtime;
	runtime.fingertip_task = make_shared<SaiPrimitives::MotionForceTask>(
		robot,
		fingertip_link_name,
		compliant_frame);
	runtime.fingertip_task->disableInternalOtg();
	runtime.fingertip_task->disableVelocitySaturation();
	runtime.fingertip_task->setDynamicDecouplingType(
		SaiPrimitives::FULL_DYNAMIC_DECOUPLING);
	runtime.fingertip_task->setPosControlGains(100.0, 20.0);
	runtime.fingertip_task->setOriControlGains(100.0, 20.0);

	runtime.initial_position =
		robot->positionInWorld(fingertip_link_name, Vector3d::Zero());
	runtime.initial_orientation =
		robot->rotationInWorld(fingertip_link_name, Matrix3d::Identity());
	runtime.orientation_axis_world =
		(runtime.initial_orientation * Vector3d::UnitZ()).normalized();
	runtime.initial_q = robot->q();

	runtime.posture_task = make_shared<SaiPrimitives::JointTask>(robot);
	runtime.posture_task->disableInternalOtg();
	runtime.posture_task->setDynamicDecouplingType(
		SaiPrimitives::FULL_DYNAMIC_DECOUPLING);
	runtime.posture_task->setGains(100.0, 20.0);
	runtime.posture_task->setGoalPosition(runtime.initial_q);

	return runtime;
}

Vector3d trajectoryOffset(const double time) {
	const double radius = 0.025;
	const double z_amplitude = 0.012;
	const double frequency = 0.12;
	const double omega = 2.0 * M_PI * frequency;
	const double angle = omega * time;
	return Vector3d(
		radius * (cos(angle) - 1.0),
		radius * sin(angle),
		z_amplitude * sin(0.5 * angle));
}

Vector3d trajectoryVelocity(const double time) {
	const double radius = 0.025;
	const double z_amplitude = 0.012;
	const double frequency = 0.12;
	const double omega = 2.0 * M_PI * frequency;
	const double angle = omega * time;
	return Vector3d(
		-radius * omega * sin(angle),
		radius * omega * cos(angle),
		0.5 * z_amplitude * omega * cos(0.5 * angle));
}

Vector3d trajectoryAcceleration(const double time) {
	const double radius = 0.025;
	const double z_amplitude = 0.012;
	const double frequency = 0.12;
	const double omega = 2.0 * M_PI * frequency;
	const double angle = omega * time;
	return Vector3d(
		-radius * omega * omega * cos(angle),
		-radius * omega * omega * sin(angle),
		-0.25 * z_amplitude * omega * omega * sin(0.5 * angle));
}

double orientationAngle(const double time) {
	const double amplitude = 0.12;
	const double frequency = 0.12;
	const double omega = 2.0 * M_PI * frequency;
	return amplitude * sin(0.5 * omega * time);
}

double orientationAngularVelocity(const double time) {
	const double amplitude = 0.12;
	const double frequency = 0.12;
	const double omega = 2.0 * M_PI * frequency;
	return 0.5 * amplitude * omega * cos(0.5 * omega * time);
}

double orientationAngularAcceleration(const double time) {
	const double amplitude = 0.12;
	const double frequency = 0.12;
	const double omega = 2.0 * M_PI * frequency;
	return -0.25 * amplitude * omega * omega * sin(0.5 * omega * time);
}

Vector3d rotationToRpy(const Matrix3d& rotation) {
	const double roll = atan2(rotation(2, 1), rotation(2, 2));
	const double pitch =
		atan2(-rotation(2, 0),
			  sqrt(rotation(2, 1) * rotation(2, 1) +
				   rotation(2, 2) * rotation(2, 2)));
	const double yaw = atan2(rotation(1, 0), rotation(0, 0));
	return Vector3d(roll, pitch, yaw);
}

VectorXd initialPandaAllegroConfiguration(const int dof) {
	if (dof != 23) {
		throw runtime_error(
			"initialPandaAllegroConfiguration expects the 23-dof "
			"Panda-Allegro model");
	}

	VectorXd q = VectorXd::Zero(dof);
	q.head<7>() << 0.0, -M_PI / 4.0, 0.0, -3.0 * M_PI / 4.0, 0.0,
		M_PI / 2.0, M_PI / 4.0;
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
