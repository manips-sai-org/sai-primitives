/*
 * Example of a Panda arm tracking a circular position trajectory in the
 * horizontal plane with a MotionForceTask. A joint posture task holds the
 * initial nominal configuration in the nullspace.
 */

#include <math.h>
#include <signal.h>

#include <fstream>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "RobotController.h"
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

const string world_file = "${EXAMPLE_25_FOLDER}/world.urdf";
const string robot_file =
	"${SAI_MODEL_URDF_FOLDER}/panda/panda_arm_sphere.urdf";
const string robot_name = "PANDA";

VectorXd ui_torques;
VectorXd control_torques;
mutex mutex_torques;

bool parseUseIdentityNullspace(const int argc, char** argv);
void printUsage(const char* program_name);
VectorXd nominalPandaConfiguration(const int dof);
MatrixXd identityWeightedPositionNullspace(
	shared_ptr<SaiModel::SaiModel> robot, const string& link_name,
	const Vector3d& pos_in_link);
void control(shared_ptr<SaiModel::SaiModel> robot,
			 shared_ptr<SaiSimulation::SaiSimulation> sim,
			 const bool use_identity_nullspace);
void simulation(shared_ptr<SaiModel::SaiModel> robot,
				shared_ptr<SaiSimulation::SaiSimulation> sim);

int main(int argc, char** argv) {
	const bool use_identity_nullspace = parseUseIdentityNullspace(argc, argv);

	SaiModel::URDF_FOLDERS["EXAMPLE_25_FOLDER"] =
		string(EXAMPLES_FOLDER) + "/25-panda_position_circle_tracking";
	cout << "Loading URDF world model file: "
		 << SaiModel::ReplaceUrdfPathPrefix(world_file) << endl;
	cout << "Nullspace matrix weighting: "
		 << (use_identity_nullspace ? "identity" : "mass") << endl;

	signal(SIGABRT, &sighandler);
	signal(SIGTERM, &sighandler);
	signal(SIGINT, &sighandler);

	auto graphics = make_shared<SaiGraphics::SaiGraphics>(world_file);
	graphics->addUIForceInteraction(robot_name);

	auto sim = make_shared<SaiSimulation::SaiSimulation>(world_file);

	auto robot = make_shared<SaiModel::SaiModel>(robot_file, false);
	const VectorXd initial_q = nominalPandaConfiguration(robot->dof());
	const VectorXd initial_dq = VectorXd::Zero(robot->dof());
	sim->setJointPositions(robot_name, initial_q);
	sim->setJointVelocities(robot_name, initial_dq);
	robot->setQ(sim->getJointPositions(robot_name));
	robot->setDq(sim->getJointVelocities(robot_name));
	robot->updateModel(true);

	ui_torques = VectorXd::Zero(robot->dof());
	control_torques = VectorXd::Zero(robot->dof());

	fSimulationRunning = true;
	thread sim_thread(simulation, robot, sim);
	thread ctrl_thread(control, robot, sim, use_identity_nullspace);

	while (graphics->isWindowOpen()) {
		graphics->updateRobotGraphics(robot_name, robot->q());
		graphics->renderGraphicsWorld();
		{
			lock_guard<mutex> lock(mutex_torques);
			ui_torques = graphics->getUITorques(robot_name);
		}
	}

	fSimulationRunning = false;
	sim_thread.join();
	ctrl_thread.join();

	return 0;
}

//------------------------------------------------------------------------------
void control(shared_ptr<SaiModel::SaiModel> robot,
			 shared_ptr<SaiSimulation::SaiSimulation> sim,
			 const bool use_identity_nullspace) {
	robot->updateModel(true);
	const int dof = robot->dof();

	const string link_name = "end-effector";
	const Vector3d pos_in_link(0.0, 0.0, 0.07);
	const Affine3d compliant_frame = Affine3d(Translation3d(pos_in_link));

	vector<Vector3d> controlled_directions_translation = {
		Vector3d::UnitX(), Vector3d::UnitY(), Vector3d::UnitZ()};
	vector<Vector3d> controlled_directions_rotation;
	auto motion_force_task = make_shared<SaiPrimitives::MotionForceTask>(
		robot, link_name, controlled_directions_translation,
		controlled_directions_rotation, compliant_frame);
	motion_force_task->disableInternalOtg();
	motion_force_task->disableVelocitySaturation();
	motion_force_task->setPosControlGains(100.0, 20.0);

	const Vector3d initial_position =
		robot->positionInWorld(link_name, pos_in_link);
	const VectorXd initial_q = robot->q();

	auto posture_task = make_shared<SaiPrimitives::JointTask>(robot);
	posture_task->disableInternalOtg();
	posture_task->setGains(50.0, 14.0);
	posture_task->setGoalPosition(initial_q);

	vector<shared_ptr<SaiPrimitives::TemplateTask>> task_list = {
		motion_force_task, posture_task};
	auto robot_controller =
		make_unique<SaiPrimitives::RobotController>(robot, task_list);

	const double circle_radius = 0.08;
	const double circle_frequency = 0.20;
	const double omega = 2.0 * M_PI * circle_frequency;
	const Vector3d circle_center =
		initial_position - circle_radius * Vector3d::UnitX();

	const string log_path =
		string(EXAMPLES_FOLDER) +
		"/25-panda_position_circle_tracking/trajectory_following.csv";
	ofstream trajectory_log(log_path);
	if (!trajectory_log.is_open()) {
		throw runtime_error("Failed to open trajectory log: " + log_path);
	}
	trajectory_log
		<< "time,goal_x,goal_y,goal_z,current_x,current_y,current_z,"
		<< "error_x,error_y,error_z,error_norm,posture_error,"
		<< "identity_nullspace\n";
	cout << "Logging trajectory following data to: " << log_path << endl;

	const double control_freq = 1000.0;
	SaiCommon::LoopTimer timer(control_freq, 1e6);
	const MatrixXd identity = MatrixXd::Identity(dof, dof);

	while (fSimulationRunning) {
		timer.waitForNextLoop();
		const double time = timer.elapsedSimTime();

		robot->setQ(sim->getJointPositions(robot_name));
		robot->setDq(sim->getJointVelocities(robot_name));
		robot->updateModel(true);

		if (use_identity_nullspace) {
			motion_force_task->updateTaskModel(identity);
			posture_task->updateTaskModel(
				identityWeightedPositionNullspace(robot, link_name, pos_in_link));
		} else {
			robot_controller->updateControllerTaskModels();
		}

		const double angle = omega * time;
		const double sin_angle = sin(angle);
		const double cos_angle = cos(angle);
		const Vector3d radial_direction(cos_angle, sin_angle, 0.0);
		const Vector3d tangent_direction(-sin_angle, cos_angle, 0.0);

		const Vector3d goal_position =
			circle_center + circle_radius * radial_direction;
		const Vector3d goal_linear_velocity =
			circle_radius * omega * tangent_direction;
		const Vector3d goal_linear_acceleration =
			-circle_radius * omega * omega * radial_direction;

		motion_force_task->setGoalPosition(goal_position);
		motion_force_task->setGoalLinearVelocity(goal_linear_velocity);
		motion_force_task->setGoalLinearAcceleration(goal_linear_acceleration);
		const Vector3d current_position =
			robot->positionInWorld(link_name, pos_in_link);
		const Vector3d position_error = goal_position - current_position;
		const double posture_error = (initial_q - robot->q()).norm();

		trajectory_log << time << "," << goal_position.x() << ","
					   << goal_position.y() << "," << goal_position.z() << ","
					   << current_position.x() << "," << current_position.y()
					   << "," << current_position.z() << ","
					   << position_error.x() << "," << position_error.y() << ","
					   << position_error.z() << "," << position_error.norm()
					   << "," << posture_error << ","
					   << (use_identity_nullspace ? 1 : 0) << "\n";

		{
			lock_guard<mutex> lock(mutex_torques);
			if (use_identity_nullspace) {
				const VectorXd motion_torques =
					motion_force_task->computeTorques();
				control_torques =
					motion_torques + posture_task->computeTorques(motion_torques);
			} else {
				control_torques = robot_controller->computeControlTorques();
			}
		}

		if (timer.elapsedCycles() % 500 == 0) {
			cout << "time: " << time << endl;
			cout << "goal position: "
				 << motion_force_task->getGoalPosition().transpose() << endl;
			cout << "current position: "
				 << current_position.transpose() << endl;
			cout << "position error: " << position_error.norm() << endl;
			cout << "posture error: " << posture_error << endl;
			cout << endl;
		}
	}

	trajectory_log.close();
	timer.stop();
	cout << "\nControl loop timer stats:\n";
	timer.printInfoPostRun();
}

//------------------------------------------------------------------------------
void simulation(shared_ptr<SaiModel::SaiModel> robot,
				shared_ptr<SaiSimulation::SaiSimulation> sim) {
	fSimulationRunning = true;

	const double sim_freq = 2000.0;
	SaiCommon::LoopTimer timer(sim_freq);

	sim->setTimestep(1.0 / sim_freq);

	while (fSimulationRunning) {
		timer.waitForNextLoop();
		{
			lock_guard<mutex> lock(mutex_torques);
			sim->setJointTorques(robot_name, control_torques + ui_torques);
		}
		sim->integrate();
	}

	timer.stop();
	cout << "\nSimulation loop timer stats:\n";
	timer.printInfoPostRun();
}

bool parseUseIdentityNullspace(const int argc, char** argv) {
	bool use_identity_nullspace = false;
	for (int i = 1; i < argc; ++i) {
		const string arg(argv[i]);
		if (arg == "--identity-nullspace" || arg == "--kinematic-nullspace") {
			use_identity_nullspace = true;
		} else if (arg == "--mass-nullspace") {
			use_identity_nullspace = false;
		} else if (arg == "-h" || arg == "--help") {
			printUsage(argv[0]);
			exit(0);
		} else {
			throw invalid_argument("Unknown argument: " + arg);
		}
	}
	return use_identity_nullspace;
}

void printUsage(const char* program_name) {
	cout << "Usage: " << program_name << " [--identity-nullspace]\n\n";
	cout << "Options:\n";
	cout << "  --identity-nullspace   Use N = I - pinv(J) J for the posture "
			"task nullspace.\n";
	cout << "  --kinematic-nullspace  Alias for --identity-nullspace.\n";
	cout << "  --mass-nullspace       Use the default dynamically consistent "
			"mass-weighted nullspace.\n";
	cout << "  -h, --help             Show this help message.\n";
}

MatrixXd identityWeightedPositionNullspace(
	shared_ptr<SaiModel::SaiModel> robot, const string& link_name,
	const Vector3d& pos_in_link) {
	const MatrixXd position_jacobian =
		robot->JWorldFrame(link_name, pos_in_link).topRows(3);
	const MatrixXd jacobian_pseudoinverse =
		SaiModel::computePseudoInverse(position_jacobian);
	return MatrixXd::Identity(robot->dof(), robot->dof()) -
		   jacobian_pseudoinverse * position_jacobian;
}

VectorXd nominalPandaConfiguration(const int dof) {
	if (dof != 7) {
		throw runtime_error(
			"nominalPandaConfiguration expects the 7-dof Panda arm model");
	}

	VectorXd q(dof);
	q << 0.0, -M_PI / 4.0, 0.0, -3.0 * M_PI / 4.0, 0.0, M_PI / 2.0,
		M_PI / 4.0;
	return q;
}
