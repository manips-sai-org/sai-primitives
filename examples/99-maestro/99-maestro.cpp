/*
 * Panda Maestro example with a 6-DoF Cartesian controller for the terminal
 * probe/end-effector link.
 */

#include <csignal>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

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

namespace {

const string world_file = "${EXAMPLE_99_FOLDER}/world.urdf";
const string robot_file = "${EXAMPLE_99_FOLDER}/panda_arm_simulation.urdf";
const string robot_name = "PANDA";
const string link_name = "end-effector";

const Vector3d goal_position(0.6, -0.2, 0.5);

Matrix3d goalOrientation() {
	Matrix3d orientation;
	orientation << 1.0, 0.0, 0.0,
		0.0, -1.0, 0.0,
		0.0, 0.0, -1.0;
	return orientation;
}

VectorXd ui_torques;
VectorXd control_torques;
mutex mutex_torques;

}  // namespace

void control(shared_ptr<SaiModel::SaiModel> robot,
			 shared_ptr<SaiSimulation::SaiSimulation> sim);
void simulation(shared_ptr<SaiModel::SaiModel> robot,
				shared_ptr<SaiSimulation::SaiSimulation> sim);

int main(int argc, char** argv) {
	SaiModel::URDF_FOLDERS["EXAMPLE_99_FOLDER"] =
		string(EXAMPLES_FOLDER) + "/99-maestro";
	cout << "Loading URDF world model file: "
		 << SaiModel::ReplaceUrdfPathPrefix(world_file) << endl;

	signal(SIGABRT, &sighandler);
	signal(SIGTERM, &sighandler);
	signal(SIGINT, &sighandler);

	auto graphics = make_shared<SaiGraphics::SaiGraphics>(world_file);
	graphics->addUIForceInteraction(robot_name);
	graphics->showLinkFrame(true, robot_name, link_name, 0.18);
	graphics->addOverlayLabel(
		"GoalPose", "Goal pose: position/orientation controller", "camera",
		20, 40, 1.0);

	auto sim = make_shared<SaiSimulation::SaiSimulation>(world_file);

	auto robot = make_shared<SaiModel::SaiModel>(robot_file, false);
	// robot->setTRobotBase(sim->getRobotBaseTransform(robot_name));
	robot->setQ(sim->getJointPositions(robot_name));
	robot->updateModel(true);

	ui_torques = VectorXd::Zero(robot->dof());
	control_torques = VectorXd::Zero(robot->dof());

	fSimulationRunning = true;
	thread sim_thread(simulation, robot, sim);
	thread ctrl_thread(control, robot, sim);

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

void control(shared_ptr<SaiModel::SaiModel> robot,
			 shared_ptr<SaiSimulation::SaiSimulation> sim) {
	robot->setQ(sim->getJointPositions(robot_name));
	robot->setDq(sim->getJointVelocities(robot_name));
	robot->updateModel(true);

	auto motion_force_task =
		make_shared<SaiPrimitives::MotionForceTask>(robot, link_name);
	motion_force_task->setPosControlGains(100.0, 20.0);
	motion_force_task->setOriControlGains(100.0, 20.0);
	motion_force_task->enableVelocitySaturation();
	// motion_force_task->enableInternalOtgJerkLimited(
	// 	0.4, 2.0, 10.0, 1.0, 4.0, 20.0);

	auto joint_task = make_shared<SaiPrimitives::JointTask>(robot);
	joint_task->setGains(100.0, 20.0);
	joint_task->setGoalPosition(robot->q());
	joint_task->enableVelocitySaturation(M_PI / 3);

	vector<shared_ptr<SaiPrimitives::TemplateTask>> task_list = {
		motion_force_task, joint_task};
	auto robot_controller =
		make_unique<SaiPrimitives::RobotController>(robot, task_list);

	const Matrix3d target_orientation = goalOrientation();
	const double control_freq = 1000.0;
	SaiCommon::LoopTimer timer(control_freq, 1e6);

	while (fSimulationRunning) {
		timer.waitForNextLoop();

		robot->setQ(sim->getJointPositions(robot_name));
		robot->setDq(sim->getJointVelocities(robot_name));
		robot->updateModel(true);

		// robot_controller->updateControllerTaskModels();
		motion_force_task->updateTaskModel(MatrixXd::Identity(robot->dof(), robot->dof()));
		joint_task->updateTaskModel(motion_force_task->getTaskAndPreviousNullspace());

		motion_force_task->setGoalPosition(goal_position);
		motion_force_task->setGoalOrientation(target_orientation);

		{
			lock_guard<mutex> lock(mutex_torques);
			control_torques = motion_force_task->computeTorques() + joint_task->computeTorques();
		}

		if (timer.elapsedCycles() % 1000 == 0) {
			cout << "time: " << timer.elapsedSimTime() << endl;
			cout << "goal position: "
				 << motion_force_task->getGoalPosition().transpose()
				 << endl;
			cout << "current position: "
				 << motion_force_task->getCurrentPosition().transpose()
				 << endl;
			cout << "position error: "
				 << motion_force_task->getPositionError().norm() << endl;
			cout << "orientation error: "
				 << motion_force_task->getOrientationError().norm() << endl;
			cout << endl;
		}
	}

	timer.stop();
	cout << "\nControl loop timer stats:\n";
	timer.printInfoPostRun();
}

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
