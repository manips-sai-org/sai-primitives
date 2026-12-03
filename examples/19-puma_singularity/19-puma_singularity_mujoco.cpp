/*
 * Example of singularity handling by smoothing Lambda in/out of singularities.
 * This variant uses MuJoCo only for visualization; SaiSimulation remains the
 * dynamics backend.
 */

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <math.h>
#include <signal.h>

#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "SaiModel.h"
#include "SaiSimulation.h"
#include "tasks/JointTask.h"
#include "tasks/MotionForceTask.h"
#include "timer/LoopTimer.h"
#include "logger/Logger.h"

bool fSimulationRunning = false;
atomic_bool g_simulation_paused{true};
atomic_bool g_initial_singularity_capture_pending{true};
void sighandler(int) { fSimulationRunning = false; }

using namespace std;
using namespace Eigen;

struct DisplaySingularityDirection {
	Vector3d direction = Vector3d::Zero();
	array<float, 4> rgba = {1.0f, 1.0f, 1.0f, 1.0f};
	double length = 0.62;
	double width = 0.010;
	bool draw_linear_arrowheads = false;
	bool draw_angular_circular_arrow = false;
};

const string world_file = "${EXAMPLE_19_FOLDER}/world.urdf";
const string robot_file = "${SAI_MODEL_URDF_FOLDER}/puma/puma.urdf";
const string robot_name = "PUMA";  // name in the world file

// ui torques and control torques
VectorXd ui_torques;
VectorXd control_torques;
VectorXd display_q;
Vector3d display_ee_position = Vector3d::Zero();
Matrix3d display_ee_orientation = Matrix3d::Identity();
Vector3d display_goal_position = Vector3d::Zero();
Matrix3d display_goal_orientation = Matrix3d::Identity();
bool display_task_frames_valid = false;
Vector3d display_initial_singularity_position = Vector3d::Zero();
vector<DisplaySingularityDirection> display_initial_singularity_directions;

// mutex for global variables between different threads
mutex mutex_torques;
mutex mutex_robot;

// switch for which type 2 singularity
bool flag_overhead_singularity = false;

enum State {
	GO_TO_SINGULARITY,
	EXIT_SINGULARITY
};

// MuJoCo visualization globals
mjModel* g_mujoco_model = nullptr;
mjvCamera g_camera;
mjvOption g_option;
mjvScene g_scene;
mjrContext g_context;

bool g_button_left = false;
bool g_button_middle = false;
bool g_button_right = false;
double g_lastx = 0.0;
double g_lasty = 0.0;
atomic_bool g_show_initial_singularity_directions{true};
atomic_bool g_show_task_frames{false};

// simulation and control loop
void control(shared_ptr<SaiModel::SaiModel> robot,
			 shared_ptr<SaiSimulation::SaiSimulation> sim);
void simulation(shared_ptr<SaiModel::SaiModel> robot,
				shared_ptr<SaiSimulation::SaiSimulation> sim);

// MuJoCo visualization
void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods);
void mouseButton(GLFWwindow* window, int button, int action, int mods);
void mouseMove(GLFWwindow* window, double xpos, double ypos);
void scroll(GLFWwindow* window, double xoffset, double yoffset);
void setMujocoQposFromVector(const mjModel* model, mjData* data, const VectorXd& q);
string createMujocoCompatibleUrdf(const string& source_urdf);
string xmlAttributeEscape(const string& text);
void replaceAll(string& text, const string& from, const string& to);
void removeEndEffectorCylinderVisual(string& xml);
void configureLighting(mjModel* model);
void configureRobotMaterials(mjModel* model);
void applyMetallicRobotMaterial();
void addGrayBackdrop();
void addCheckerboardFloor();
void addCoordinateFrame(
	const Vector3d& position,
	const Matrix3d& orientation,
	const double length,
	const double width,
	const double alpha);
void addTaskFrames();
void addDirectionCylinder(
	const Vector3d& start,
	const Vector3d& direction,
	const double length,
	const double width,
	const float rgba[4]);
void addArrowFromEndpoint(
	const Vector3d& endpoint,
	const Vector3d& outward_direction,
	const double length,
	const double width,
	const float rgba[4]);
void addLinearDirectionArrowheads(
	const Vector3d& center,
	const Vector3d& direction,
	const double length,
	const double width,
	const float rgba[4]);
void addCircularArrowAroundDirection(
	const Vector3d& center,
	const Vector3d& direction,
	const double width,
	const float rgba[4]);
void addInitialSingularityDirections();
void updateInitialSingularityDirections(
	const Vector3d& start,
	const vector<SaiPrimitives::Singularity>& singularities);
MatrixXd singularVsKinematicHessianV(
	shared_ptr<SaiModel::SaiModel> robot,
	const string& link_name,
	const Affine3d& compliant_frame,
	const vector<SaiPrimitives::Singularity>& singularities);
void printSingularVsKinematicHessianV(
	const MatrixXd& singular_vs_hessian_vs,
	const vector<SaiPrimitives::Singularity>& singularities);
vector<SaiPrimitives::Singularity> classifyInitialSingularities(
	shared_ptr<SaiModel::SaiModel> robot);
void printInitialSingularities(
	const Vector3d& start,
	const vector<SaiPrimitives::Singularity>& singularities);
void addSceneLight(
	const int type,
	const float pos[3],
	const float dir[3],
	const float ambient[3],
	const float diffuse[3],
	const float specular[3],
	const bool cast_shadow);
void renderMujocoFrame(mjData* data);

//------------ main function
int main(int argc, char** argv) {
	SaiModel::URDF_FOLDERS["EXAMPLE_19_FOLDER"] =
		string(EXAMPLES_FOLDER) + "/19-puma_singularity";
	cout << "Loading URDF world model file: " << world_file << endl;

	// set up signal handler
	signal(SIGABRT, &sighandler);
	signal(SIGTERM, &sighandler);
	signal(SIGINT, &sighandler);

	// load simulation world
	auto sim = make_shared<SaiSimulation::SaiSimulation>(world_file);
	VectorXd init_q = sim->getJointPositions(robot_name);

	// /*
	// 	Type 2 described in Marcelo's paper
	// */
	// init_q(1) = - M_PI / 4;
	// init_q(2) = M_PI / 4 + M_PI / 2;
	// init_q(3) = M_PI / 2;
	// init_q(4) = 0;
	// init_q(5) = M_PI;

	/*
		Extended elbow condition
	*/
	init_q(0) = M_PI / 4;
	init_q(1) = 0;
	init_q(2) = M_PI / 2;
	init_q(3) = M_PI / 2;
	// init_q(4) = 0;
	init_q(4) = 0;
	// init_q(5) = 0;

	sim->setJointPositions(robot_name, init_q);

	// load robots
	auto robot = make_shared<SaiModel::SaiModel>(robot_file, false);
	robot->setQ(sim->getJointPositions(robot_name));
	robot->updateModel(true);

	// intitialize global torques variables
	ui_torques = VectorXd::Zero(robot->dof());
	control_torques = VectorXd::Zero(robot->dof());
	display_q = robot->q();
	display_ee_position = robot->position("end-effector");
	display_ee_orientation = robot->rotation("end-effector");
	display_goal_position = display_ee_position;
	display_goal_orientation = display_ee_orientation;
	display_task_frames_valid = true;

	if (argc > 1 && string(argv[1]) == "--print-initial-singularities") {
		const auto singularities = classifyInitialSingularities(robot);
		printInitialSingularities(
			robot->position("end-effector"),
			singularities);
		printSingularVsKinematicHessianV(
			singularVsKinematicHessianV(
				robot,
				"end-effector",
				Affine3d::Identity(),
				singularities),
			singularities);
		return 0;
	}

	const string mujoco_robot_file =
		createMujocoCompatibleUrdf(SaiModel::ReplaceUrdfPathPrefix(robot_file));
	cout << "Loading MuJoCo robot model file: " << mujoco_robot_file << endl;
	char mujoco_error[1024] = "";
	g_mujoco_model =
		mj_loadXML(mujoco_robot_file.c_str(), nullptr, mujoco_error, sizeof(mujoco_error));
	if (!g_mujoco_model) {
		cerr << "Failed to load MuJoCo model: " << mujoco_error << endl;
		return 1;
	}
	configureLighting(g_mujoco_model);
	configureRobotMaterials(g_mujoco_model);

	mjData* mujoco_data = mj_makeData(g_mujoco_model);
	if (!mujoco_data) {
		cerr << "Failed to allocate MuJoCo data" << endl;
		mj_deleteModel(g_mujoco_model);
		return 1;
	}
	setMujocoQposFromVector(g_mujoco_model, mujoco_data, init_q);
	mj_forward(g_mujoco_model, mujoco_data);

	if (!glfwInit()) {
		cerr << "Failed to initialize GLFW" << endl;
		mj_deleteData(mujoco_data);
		mj_deleteModel(g_mujoco_model);
		return 1;
	}

	GLFWwindow* window =
		glfwCreateWindow(1400, 900, "PUMA singularity - MuJoCo", nullptr, nullptr);
	if (!window) {
		cerr << "Failed to create GLFW window" << endl;
		glfwTerminate();
		mj_deleteData(mujoco_data);
		mj_deleteModel(g_mujoco_model);
		return 1;
	}

	glfwMakeContextCurrent(window);
	glfwSwapInterval(1);
	glfwSetKeyCallback(window, keyCallback);
	glfwSetMouseButtonCallback(window, mouseButton);
	glfwSetCursorPosCallback(window, mouseMove);
	glfwSetScrollCallback(window, scroll);

	mjv_defaultCamera(&g_camera);
	mjv_defaultOption(&g_option);
	mjv_defaultScene(&g_scene);
	mjr_defaultContext(&g_context);
	mjv_makeScene(g_mujoco_model, &g_scene, 10000);
	mjr_makeContext(g_mujoco_model, &g_context, mjFONTSCALE_150);

	g_camera.azimuth = 135.0;
	g_camera.elevation = -20.0;
	g_camera.distance = 2.2;
	g_camera.lookat[0] = 0.0;
	g_camera.lookat[1] = 0.0;
	g_camera.lookat[2] = 0.7;

	// start the simulation thread first
	fSimulationRunning = true;
	g_simulation_paused = true;
	g_initial_singularity_capture_pending = true;
	cout << "Running one controller cycle to classify singularities, then pausing." << endl;
	cout << "Press Space in the MuJoCo window to start/resume." << endl;
	thread sim_thread(simulation, robot, sim);

	// next start the control thread
	thread ctrl_thread(control, robot, sim);

	// while window is open:
	while (fSimulationRunning && !glfwWindowShouldClose(window)) {
		{
			lock_guard<mutex> lock(mutex_robot);
			setMujocoQposFromVector(g_mujoco_model, mujoco_data, display_q);
		}
		renderMujocoFrame(mujoco_data);

			mjrRect viewport = {0, 0, 0, 0};
			glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
			mjr_render(viewport, &g_scene, &g_context);
			const char* run_status = g_simulation_paused.load()
										 ? "PAUSED | Space starts | S singular dirs | F frames | ESC exits"
										 : "RUNNING | Space pauses | S singular dirs | F frames | ESC exits";
			mjr_overlay(
				mjFONT_NORMAL,
				mjGRID_TOPLEFT,
				viewport,
				"PUMA singularity",
				run_status,
				&g_context);

		glfwSwapBuffers(window);
		glfwPollEvents();
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	// stop simulation
	fSimulationRunning = false;
	sim_thread.join();
	ctrl_thread.join();

	mjv_freeScene(&g_scene);
	mjr_freeContext(&g_context);
	glfwDestroyWindow(window);
	glfwTerminate();
	mj_deleteData(mujoco_data);
	mj_deleteModel(g_mujoco_model);
	g_mujoco_model = nullptr;

	return 0;
}

//------------------------------------------------------------------------------
void control(shared_ptr<SaiModel::SaiModel> robot,
			 shared_ptr<SaiSimulation::SaiSimulation> sim) {
	// update robot model and initialize control vectors
	robot->updateModel(true);
	int dof = robot->dof();
	MatrixXd N_prec = MatrixXd::Identity(dof, dof);

	// Position plus orientation task
	string link_name = "end-effector";
	// Vector3d pos_in_link = Vector3d(0.0, 0.0, 0.07);
	Vector3d pos_in_link = Vector3d(0.0, 0.0, 0.0);
	Affine3d compliant_frame = Affine3d(Translation3d(pos_in_link));
	compliant_frame.linear() = AngleAxisd(M_PI, Vector3d::UnitZ()).toRotationMatrix();

	// Full motion force task
	auto motion_force_task = make_unique<SaiPrimitives::MotionForceTask>(
		robot, link_name, compliant_frame);
	motion_force_task->setSingularityHandlingGains(10, 10);
	// motion_force_task->setBoundedInertiaEstimateThreshold(0, 0);
	motion_force_task->setDynamicDecouplingType(SaiPrimitives::FULL_DYNAMIC_DECOUPLING);
	motion_force_task->getSingularityHandler().setType2Velocity(2 * M_PI);
	motion_force_task->getSingularityHandler().setType1Velocity(0.8 * M_PI, 0.8 * M_PI);
	// motion_force_task->getSingularityHandler().setType1RampFactor(2);
	motion_force_task->disableInternalOtg();
	motion_force_task->enableVelocitySaturation(0.15, M_PI / 4);
	// motion_force_task->enableInternalOtgTrackingMode();
	motion_force_task->getSingularityHandler().setType1Tol(4e-2);

	// // Partial motion force task
	// vector<Vector3d> controlled_directions_translation = {
	// 	Vector3d::UnitX(), Vector3d::UnitY(), Vector3d::UnitZ()};
	// vector<Vector3d> controlled_directions_rotation = {};
	// auto motion_force_task = make_shared<SaiPrimitives::MotionForceTask>(
	// 	robot, link_name, controlled_directions_translation,
	// 	controlled_directions_rotation);

	VectorXd motion_force_task_torques = VectorXd::Zero(dof);

	// no gains setting here, using the default task values
	const Matrix3d initial_orientation = robot->rotation(link_name);
	const Vector3d initial_position = robot->position(link_name, pos_in_link);

	// singularity cases
	// if overhead, then move robot to overhead, then move out
	// if wrist lock, then start robot in wrist lock, and translate in z-axis
	// and rotate about z-axis by 15 degrees

	// desired position based on singularity testing
	Matrix3d desired_orientation = Matrix3d::Identity();
	if (flag_overhead_singularity) {
		desired_orientation = AngleAxisd(M_PI / 2, Vector3d::UnitY()).toRotationMatrix();
		// motion_force_task->setGoalPosition(Vector3d(-0.12, 0.12, 1.3));
		motion_force_task->setGoalPosition(Vector3d(0, 0, 1.3));
	} else {
	}
	// motion_force_task->setGoalOrientation(desired_orientation);

	// joint task to control the redundancy
	// using default gains and interpolation settings
	auto joint_task = make_unique<SaiPrimitives::JointTask>(robot);
	joint_task->setGains(100, 20);
	VectorXd joint_task_torques = VectorXd::Zero(dof);

	VectorXd initial_q = robot->q();
	joint_task->setGoalPosition(initial_q);

	SaiCommon::Logger logger(
		string(EXAMPLES_FOLDER) + "/19-puma_singularity/puma_singularity_mujoco",
		false);
	VectorXd svalues = VectorXd::Zero(6);
	VectorXd evalues = VectorXd::Zero(6);
	VectorXd robot_q = robot->q();
	VectorXd robot_dq = robot->dq();
	Vector3d ee_pos_log = Vector3d::Zero();
	Vector3d goal_pos = Vector3d::Zero();
	logger.addToLog(svalues, "svalues");
	logger.addToLog(evalues, "evalues");
	logger.addToLog(robot_q, "robot_q");
	logger.addToLog(robot_dq, "robot_dq");
	logger.addToLog(ee_pos_log, "ee_pos");
	logger.addToLog(goal_pos, "goal_pos");
	logger.start();

	int state = GO_TO_SINGULARITY;
	double start_time = 0;
	Vector3d starting_ee_pos;
	Matrix3d starting_ee_ori;
	int cnt = 0;

	// create a loop timer
	double control_freq = 1000;
	SaiCommon::LoopTimer timer(control_freq, 1e6);
	double time = 0.0;

	while (fSimulationRunning) {
		timer.waitForNextLoop();
		const bool capture_initial_singularities =
			g_initial_singularity_capture_pending.load();
		if (g_simulation_paused.load() && !capture_initial_singularities) {
			lock_guard<mutex> lock(mutex_torques);
			control_torques.setZero();
			continue;
		}
		if (!capture_initial_singularities) {
			time += 1.0 / control_freq;
		}

		// read joint positions, velocities, update model
		robot->setQ(sim->getJointPositions(robot_name));
		robot->setDq(sim->getJointVelocities(robot_name));
		robot->updateModel(true);
		{
			lock_guard<mutex> lock(mutex_robot);
			display_q = robot->q();
			display_ee_position = robot->position(link_name, compliant_frame.translation());
			display_ee_orientation = robot->rotation(link_name, compliant_frame.linear());
			display_goal_position = motion_force_task->getGoalPosition();
			display_goal_orientation = motion_force_task->getGoalOrientation();
			display_task_frames_valid = true;
		}

		// update kinematics
		Vector3d ee_pos = robot->position(link_name, compliant_frame.translation());
		std::cout << "ee position: " << ee_pos.transpose() << "\n";
		Matrix3d ee_ori = robot->rotation(link_name, compliant_frame.linear());
		robot_q = robot->q();
		robot_dq = robot->dq();
		ee_pos_log = ee_pos;
		goal_pos = motion_force_task->getGoalPosition();

		// state transition logic
		if (time - start_time > 4 && state == GO_TO_SINGULARITY) {
			// std::cout << "Updated direction\n";
			starting_ee_pos = ee_pos;
			starting_ee_ori = ee_ori;
			// motion_force_task->setGoalPosition(starting_ee_pos + Vector3d(-0.25, 0, 0));
			motion_force_task->setGoalPosition(starting_ee_pos + Vector3d(0, 0, -0.2));
			// motion_force_task->setGoalOrientation(starting_ee_ori * AngleAxisd(15 * M_PI / 180, Vector3d::UnitZ()));
			motion_force_task->setGoalOrientation(starting_ee_ori * AngleAxisd(90 * M_PI / 180, Vector3d::UnitZ()).toRotationMatrix());
			// motion_force_task->setGoalOrientation(AngleAxisd(15 * M_PI / 180, Vector3d::UnitZ()).toRotationMatrix() * starting_ee_ori);
			state = EXIT_SINGULARITY;
			start_time = time;
		}

		if (time - start_time > 4 && state == EXIT_SINGULARITY) {
			if (cnt == 0) {
				motion_force_task->setGoalPosition(starting_ee_pos);
				// motion_force_task->setGoalOrientation(starting_ee_ori);
			} else if (cnt == 1) {
				// motion_force_task->setGoalPosition(starting_ee_pos + Vector3d(0, 0.25, 0));
				motion_force_task->setGoalPosition(starting_ee_pos + Vector3d(0, 0, -0.2));
				motion_force_task->setGoalOrientation(starting_ee_ori * AngleAxisd(90 * M_PI / 180, Vector3d::UnitZ()).toRotationMatrix());
			} else if (cnt == 2) {
				motion_force_task->setGoalPosition(starting_ee_pos);
				// motion_force_task->setGoalOrientation(starting_ee_ori);
			} else if (cnt == 3) {
				// motion_force_task->setGoalPosition(starting_ee_pos + Vector3d(-0.25, 0, 0));
				motion_force_task->setGoalPosition(starting_ee_pos + Vector3d(0, 0, -0.2));
				motion_force_task->setGoalOrientation(starting_ee_ori * AngleAxisd(90 * M_PI / 180, Vector3d::UnitZ()).toRotationMatrix());
			}
			start_time = time;
			cnt++;
			if (cnt == 4) {
				cnt = 0;
			}
		}

		// std::cout << "pos error: " << motion_force_task->getPositionError().norm() << "\n";
		// std::cout << "ori error: " << motion_force_task->getOrientationError().norm() << "\n";

		// update tasks model. Order is important to define the hierarchy
		N_prec = MatrixXd::Identity(dof, dof);
			{
				lock_guard<mutex> lock(mutex_robot);
				motion_force_task->updateTaskModel(N_prec);
			}
			if (capture_initial_singularities) {
				const auto& active_singularities =
					motion_force_task->getSingularityHandler().getActiveSingularities();
				updateInitialSingularityDirections(
					ee_pos,
					active_singularities);
				printSingularVsKinematicHessianV(
					singularVsKinematicHessianV(
						robot,
						link_name,
						compliant_frame,
						active_singularities),
					active_singularities);
				g_initial_singularity_capture_pending = false;
				g_simulation_paused = true;
				lock_guard<mutex> lock(mutex_torques);
			control_torques.setZero();
			continue;
		}
		N_prec = motion_force_task->getTaskAndPreviousNullspace();
		// after each task, need to update the nullspace
		// of the previous tasks in order to garantee
		// the dyamic consistency

		joint_task->updateTaskModel(N_prec);

		// compute torques for the different tasks
		motion_force_task_torques = motion_force_task->computeTorques();
		joint_task_torques = joint_task->computeTorques();
		svalues =
			motion_force_task->getSingularityHandler().getSingularValues();
		evalues =
			motion_force_task->getSingularityHandler().getSingularEigenValues();

		//------ compute the final torques
		{
			lock_guard<mutex> lock(mutex_torques);
			control_torques = motion_force_task_torques + joint_task_torques;
		}

		// -------------------------------------------
			if (timer.elapsedCycles() % 500 == 0) {
				cout << "time: " << time << endl;
					cout << "position error : "
						 << (motion_force_task->getGoalPosition() -
							 motion_force_task->getCurrentPosition())
								.norm()
						 << endl;
					cout << endl;
				}
	}
	logger.stop();
	timer.stop();
	cout << "\nControl loop timer stats:\n";
	timer.printInfoPostRun();
}

//------------------------------------------------------------------------------
void simulation(shared_ptr<SaiModel::SaiModel> robot,
				shared_ptr<SaiSimulation::SaiSimulation> sim) {
	fSimulationRunning = true;

	sim->disableJointLimits(robot_name);

	// create a timer
	double sim_freq = 2000;
	SaiCommon::LoopTimer timer(sim_freq);

	sim->setTimestep(1.0 / sim_freq);

	while (fSimulationRunning) {
		timer.waitForNextLoop();
		if (g_simulation_paused.load()) {
			continue;
		}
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

//------------------------------------------------------------------------------
void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods) {
	(void)scancode;
	(void)mods;
	if (action == GLFW_PRESS && key == GLFW_KEY_ESCAPE) {
		glfwSetWindowShouldClose(window, GLFW_TRUE);
	}
	if (action == GLFW_PRESS && key == GLFW_KEY_SPACE) {
		const bool pause = !g_simulation_paused.load();
		g_simulation_paused = pause;
		cout << (pause ? "Simulation paused." : "Simulation running.") << endl;
	}
	if (action == GLFW_PRESS && key == GLFW_KEY_S) {
		const bool show = !g_show_initial_singularity_directions.load();
		g_show_initial_singularity_directions = show;
		cout << "Initial singular directions "
			 << (show ? "shown." : "hidden.") << endl;
	}
	if (action == GLFW_PRESS && key == GLFW_KEY_F) {
		const bool show = !g_show_task_frames.load();
		g_show_task_frames = show;
		cout << "End-effector and goal frames "
			 << (show ? "shown." : "hidden.") << endl;
	}
}

//------------------------------------------------------------------------------
void mouseButton(GLFWwindow* window, int button, int action, int mods) {
	(void)button;
	(void)action;
	(void)mods;
	g_button_left = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
	g_button_middle = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
	g_button_right = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
	glfwGetCursorPos(window, &g_lastx, &g_lasty);
}

//------------------------------------------------------------------------------
void mouseMove(GLFWwindow* window, double xpos, double ypos) {
	const double dx = xpos - g_lastx;
	const double dy = ypos - g_lasty;
	g_lastx = xpos;
	g_lasty = ypos;
	if (!g_button_left && !g_button_middle && !g_button_right) {
		return;
	}

	int width = 0;
	int height = 0;
	glfwGetWindowSize(window, &width, &height);
	const bool shift =
		glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
		glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;

	mjtMouse action = mjMOUSE_MOVE_H;
	if (g_button_right) {
		action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
	} else if (g_button_left) {
		action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
	} else if (g_button_middle) {
		action = mjMOUSE_ZOOM;
	}
	mjv_moveCamera(
		g_mujoco_model,
		action,
		dx / std::max(1, height),
		dy / std::max(1, height),
		&g_scene,
		&g_camera);
}

//------------------------------------------------------------------------------
void scroll(GLFWwindow* window, double xoffset, double yoffset) {
	(void)window;
	(void)xoffset;
	mjv_moveCamera(g_mujoco_model, mjMOUSE_ZOOM, 0.0, -0.05 * yoffset, &g_scene, &g_camera);
}

//------------------------------------------------------------------------------
void setMujocoQposFromVector(const mjModel* model, mjData* data, const VectorXd& q) {
	const int n = std::min<int>(model->nq, q.size());
	for (int i = 0; i < n; ++i) {
		data->qpos[i] = q(i);
	}
}

//------------------------------------------------------------------------------
string createMujocoCompatibleUrdf(const string& source_urdf) {
	ifstream input(source_urdf);
	if (!input) {
		throw runtime_error("Failed to open PUMA URDF for MuJoCo: " + source_urdf);
	}

	string xml{
		istreambuf_iterator<char>(input),
		istreambuf_iterator<char>()};
	const filesystem::path output_path =
		filesystem::temp_directory_path() / "sai_primitives_19_puma_mujoco.urdf";
	removeEndEffectorCylinderVisual(xml);
	if (xml.find("<mujoco>") == string::npos) {
		const size_t robot_tag_start = xml.find("<robot");
		const size_t robot_tag_end = xml.find('>', robot_tag_start);
		if (robot_tag_start == string::npos || robot_tag_end == string::npos) {
			throw runtime_error("Could not find root <robot> tag in: " + source_urdf);
		}

		const filesystem::path source_meshdir =
			filesystem::absolute(filesystem::path(source_urdf)).parent_path();
		const filesystem::path hq_meshdir =
			filesystem::absolute(
				filesystem::path(EXAMPLES_FOLDER) / "19-puma_singularity" / "puma_hq_meshes");
		const bool use_hq_meshes =
			filesystem::exists(hq_meshdir / "base_hq.obj") &&
			filesystem::exists(hq_meshdir / "shoulder_hq.obj") &&
			filesystem::exists(hq_meshdir / "upper_arm_hq.obj") &&
			filesystem::exists(hq_meshdir / "lower_arm_hq.obj") &&
			filesystem::exists(hq_meshdir / "hand_hq.obj") &&
			filesystem::exists(hq_meshdir / "finger_hq.obj");
		const filesystem::path meshdir = use_hq_meshes ? hq_meshdir : source_meshdir;
		if (use_hq_meshes) {
			replaceAll(xml, "meshes/base_bl.obj", "base_hq.obj");
			replaceAll(xml, "meshes/shoulder_bl.obj", "shoulder_hq.obj");
			replaceAll(xml, "meshes/upper_arm_bl.obj", "upper_arm_hq.obj");
			replaceAll(xml, "meshes/lower_arm_bl.obj", "lower_arm_hq.obj");
			replaceAll(xml, "meshes/hand_bl.obj", "hand_hq.obj");
			replaceAll(xml, "meshes/finger_bl.obj", "finger_hq.obj");
		}
		const string compiler_block =
			"\n\t<mujoco>\n"
			"\t\t<compiler meshdir=\"" +
			xmlAttributeEscape(meshdir.string()) +
			"\" balanceinertia=\"true\" discardvisual=\"false\" fusestatic=\"false\" strippath=\"false\" />\n"
			"\t</mujoco>\n";
		xml.insert(robot_tag_end + 1, compiler_block);
	}

	ofstream output(output_path);
	if (!output) {
		throw runtime_error("Failed to create MuJoCo-compatible URDF: " + output_path.string());
	}
	output << xml;
	return output_path.string();
}

//------------------------------------------------------------------------------
string xmlAttributeEscape(const string& text) {
	string escaped;
	escaped.reserve(text.size());
	for (const char ch : text) {
		switch (ch) {
			case '&':
				escaped += "&amp;";
				break;
			case '"':
				escaped += "&quot;";
				break;
			case '\'':
				escaped += "&apos;";
				break;
			case '<':
				escaped += "&lt;";
				break;
			case '>':
				escaped += "&gt;";
				break;
			default:
				escaped += ch;
				break;
		}
	}
	return escaped;
}

//------------------------------------------------------------------------------
void replaceAll(string& text, const string& from, const string& to) {
	if (from.empty()) {
		return;
	}

	size_t pos = 0;
	while ((pos = text.find(from, pos)) != string::npos) {
		text.replace(pos, from.length(), to);
		pos += to.length();
	}
}

//------------------------------------------------------------------------------
void removeEndEffectorCylinderVisual(string& xml) {
	const size_t link_start = xml.find("<link name=\"end-effector\"");
	if (link_start == string::npos) {
		return;
	}

	const size_t link_open_end = xml.find('>', link_start);
	size_t link_end = xml.find("</link>", link_open_end);
	if (link_open_end == string::npos || link_end == string::npos) {
		return;
	}

	size_t visual_start = xml.find("<visual", link_open_end);
	while (visual_start != string::npos && visual_start < link_end) {
		const size_t visual_open_end = xml.find('>', visual_start);
		const size_t visual_end = xml.find("</visual>", visual_open_end);
		if (visual_open_end == string::npos ||
			visual_end == string::npos ||
			visual_end > link_end) {
			return;
		}

		const size_t cylinder = xml.find("<cylinder", visual_open_end);
		if (cylinder != string::npos && cylinder < visual_end) {
			xml.erase(visual_start, visual_end + string("</visual>").size() - visual_start);
			return;
		}

		visual_start = xml.find("<visual", visual_end + string("</visual>").size());
		link_end = xml.find("</link>", link_open_end);
	}
}

void configureLighting(mjModel* model) {
	model->vis.headlight.active = 1;
	model->vis.headlight.ambient[0] = 0.18f;
	model->vis.headlight.ambient[1] = 0.18f;
	model->vis.headlight.ambient[2] = 0.18f;
	model->vis.headlight.diffuse[0] = 0.48f;
	model->vis.headlight.diffuse[1] = 0.48f;
	model->vis.headlight.diffuse[2] = 0.48f;
	model->vis.headlight.specular[0] = 0.20f;
	model->vis.headlight.specular[1] = 0.20f;
	model->vis.headlight.specular[2] = 0.20f;
}

//------------------------------------------------------------------------------
void configureRobotMaterials(mjModel* model) {
	for (int material_id = 0; material_id < model->nmat; ++material_id) {
		model->mat_rgba[4 * material_id + 0] = 0.62f;
		model->mat_rgba[4 * material_id + 1] = 0.66f;
		model->mat_rgba[4 * material_id + 2] = 0.68f;
		model->mat_rgba[4 * material_id + 3] = 1.0f;
		model->mat_specular[material_id] = 0.85f;
		model->mat_shininess[material_id] = 0.88f;
		model->mat_reflectance[material_id] = 0.22f;
	}
}

//------------------------------------------------------------------------------
void applyMetallicRobotMaterial() {
	for (int geom_id = 0; geom_id < g_scene.ngeom; ++geom_id) {
		mjvGeom& geom = g_scene.geoms[geom_id];
		if (geom.objtype != mjOBJ_GEOM || geom.objid < 0) {
			continue;
		}

		geom.rgba[0] = 0.62f;
		geom.rgba[1] = 0.66f;
		geom.rgba[2] = 0.68f;
		geom.rgba[3] = 1.0f;
		geom.specular = 0.85f;
		geom.shininess = 0.88f;
		geom.reflectance = 0.22f;
	}
}

//------------------------------------------------------------------------------
void addGrayBackdrop() {
	if (g_scene.ngeom >= g_scene.maxgeom) {
		return;
	}

	mjvGeom* backdrop = &g_scene.geoms[g_scene.ngeom++];
	const mjtNum size[3] = {32.0, 0.0, 0.0};
	const mjtNum pos[3] = {0.0, 0.0, 1.0};
	const mjtNum mat[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
	const float rgba[4] = {0.68f, 0.70f, 0.72f, 1.0f};
	mjv_initGeom(backdrop, mjGEOM_SPHERE, size, pos, mat, rgba);
	backdrop->objtype = mjOBJ_UNKNOWN;
	backdrop->objid = -1;
	backdrop->category = mjCAT_DECOR;
	backdrop->matid = -1;
	backdrop->segid = -1;
	backdrop->emission = 1.0f;
	backdrop->specular = 0.0f;
	backdrop->shininess = 0.0f;
	backdrop->reflectance = 0.0f;
}

//------------------------------------------------------------------------------
void addCheckerboardFloor() {
	constexpr int tiles_per_side = 48;
	constexpr double tile_size = 0.5;
	constexpr double half_extent = tiles_per_side * tile_size / 2.0;
	const mjtNum mat[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
	const mjtNum base_size[3] = {half_extent, half_extent, 0.001};
	const mjtNum base_pos[3] = {0.0, 0.0, -0.013};
	const mjtNum checker_base_size[3] = {half_extent, half_extent, 0.001};
	const mjtNum checker_base_pos[3] = {0.0, 0.0, -0.010};
	const mjtNum size[3] = {tile_size / 2.0, tile_size / 2.0, 0.0015};
	const float base_rgba[4] = {0.56f, 0.57f, 0.58f, 1.0f};
	const float light_rgba[4] = {0.82f, 0.82f, 0.80f, 1.0f};
	const float dark_rgba[4] = {0.38f, 0.39f, 0.40f, 1.0f};

	if (g_scene.ngeom + 2 >= g_scene.maxgeom) {
		return;
	}

	mjvGeom* base = &g_scene.geoms[g_scene.ngeom++];
	mjv_initGeom(base, mjGEOM_BOX, base_size, base_pos, mat, base_rgba);
	base->objtype = mjOBJ_UNKNOWN;
	base->objid = -1;
	base->category = mjCAT_DECOR;
	base->matid = -1;
	base->segid = -1;
	base->emission = 0.0f;
	base->specular = 0.03f;
	base->shininess = 0.03f;
	base->reflectance = 0.0f;

	mjvGeom* checker_base = &g_scene.geoms[g_scene.ngeom++];
	mjv_initGeom(checker_base, mjGEOM_BOX, checker_base_size, checker_base_pos, mat, light_rgba);
	checker_base->objtype = mjOBJ_UNKNOWN;
	checker_base->objid = -1;
	checker_base->category = mjCAT_DECOR;
	checker_base->matid = -1;
	checker_base->segid = -1;
	checker_base->emission = 0.0f;
	checker_base->specular = 0.05f;
	checker_base->shininess = 0.05f;
	checker_base->reflectance = 0.0f;

	for (int ix = 0; ix < tiles_per_side; ++ix) {
		for (int iy = 0; iy < tiles_per_side; ++iy) {
			if ((ix + iy) % 2 == 0) {
				continue;
			}

			if (g_scene.ngeom >= g_scene.maxgeom) {
				return;
			}

			const double x = -half_extent + tile_size * (ix + 0.5);
			const double y = -half_extent + tile_size * (iy + 0.5);
			const mjtNum pos[3] = {x, y, -0.006};
			mjvGeom* tile = &g_scene.geoms[g_scene.ngeom++];
			mjv_initGeom(tile, mjGEOM_BOX, size, pos, mat, dark_rgba);
			tile->objtype = mjOBJ_UNKNOWN;
			tile->objid = -1;
			tile->category = mjCAT_DECOR;
			tile->matid = -1;
			tile->segid = -1;
			tile->emission = 0.0f;
			tile->specular = 0.05f;
			tile->shininess = 0.05f;
			tile->reflectance = 0.0f;
		}
	}
}

//------------------------------------------------------------------------------
void addCoordinateFrame(
	const Vector3d& position,
	const Matrix3d& orientation,
	const double length,
	const double width,
	const double alpha) {
	if (g_scene.ngeom + 4 >= g_scene.maxgeom) {
		return;
	}

	const mjtNum identity[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
	const mjtNum origin_size[3] = {width * 1.6, 0.0, 0.0};
	const mjtNum origin_pos[3] = {position.x(), position.y(), position.z()};
	const float origin_rgba[4] = {0.98f, 0.98f, 0.98f, static_cast<float>(alpha)};
	mjvGeom* origin = &g_scene.geoms[g_scene.ngeom++];
	mjv_initGeom(origin, mjGEOM_SPHERE, origin_size, origin_pos, identity, origin_rgba);
	origin->objtype = mjOBJ_UNKNOWN;
	origin->objid = -1;
	origin->category = mjCAT_DECOR;
	origin->matid = -1;
	origin->segid = -1;
	origin->emission = 0.15f;
	origin->specular = 0.15f;
	origin->shininess = 0.30f;
	origin->reflectance = 0.0f;

	const float axis_rgba[3][4] = {
		{1.0f, 0.08f, 0.04f, static_cast<float>(alpha)},
		{0.10f, 0.82f, 0.16f, static_cast<float>(alpha)},
		{0.12f, 0.32f, 1.0f, static_cast<float>(alpha)}};
	const mjtNum zero_size[3] = {0.0, 0.0, 0.0};
	const mjtNum zero_pos[3] = {0.0, 0.0, 0.0};
	const mjtNum from[3] = {position.x(), position.y(), position.z()};

	for (int axis = 0; axis < 3; ++axis) {
		const Vector3d axis_end = position + length * orientation.col(axis);
		const mjtNum to[3] = {axis_end.x(), axis_end.y(), axis_end.z()};
		mjvGeom* axis_geom = &g_scene.geoms[g_scene.ngeom++];
		mjv_initGeom(axis_geom, mjGEOM_ARROW, zero_size, zero_pos, identity, axis_rgba[axis]);
		mjv_connector(axis_geom, mjGEOM_ARROW, width, from, to);
		axis_geom->objtype = mjOBJ_UNKNOWN;
		axis_geom->objid = -1;
		axis_geom->category = mjCAT_DECOR;
		axis_geom->matid = -1;
		axis_geom->segid = -1;
		axis_geom->emission = 0.20f;
		axis_geom->specular = 0.25f;
		axis_geom->shininess = 0.35f;
		axis_geom->reflectance = 0.0f;
	}
}

//------------------------------------------------------------------------------
void addTaskFrames() {
	if (!g_show_task_frames.load()) {
		return;
	}

	Vector3d ee_position;
	Matrix3d ee_orientation;
	Vector3d goal_position;
	Matrix3d goal_orientation;
	bool frames_valid = false;
	{
		lock_guard<mutex> lock(mutex_robot);
		ee_position = display_ee_position;
		ee_orientation = display_ee_orientation;
		goal_position = display_goal_position;
		goal_orientation = display_goal_orientation;
		frames_valid = display_task_frames_valid;
	}

	if (!frames_valid) {
		return;
	}

	addCoordinateFrame(goal_position, goal_orientation, 0.40, 0.008, 1.0);
	addCoordinateFrame(ee_position, ee_orientation, 0.30, 0.010, 1.0);
}

//------------------------------------------------------------------------------
void addDirectionCylinder(
	const Vector3d& start,
	const Vector3d& direction,
	const double length,
	const double width,
	const float rgba[4]) {
	const double direction_norm = direction.norm();
	if (direction_norm < 1e-6 || g_scene.ngeom >= g_scene.maxgeom) {
		return;
	}

	const Vector3d unit_direction = direction / direction_norm;
	const Vector3d from_point = start - 0.5 * length * unit_direction;
	const Vector3d to_point = start + 0.5 * length * unit_direction;
	const mjtNum identity[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
	const mjtNum cylinder_size[3] = {0.0, 0.0, 0.0};
	const mjtNum cylinder_pos[3] = {0.0, 0.0, 0.0};
	const mjtNum from[3] = {from_point.x(), from_point.y(), from_point.z()};
	const mjtNum to[3] = {to_point.x(), to_point.y(), to_point.z()};
	mjvGeom* cylinder = &g_scene.geoms[g_scene.ngeom++];
	mjv_initGeom(cylinder, mjGEOM_CYLINDER, cylinder_size, cylinder_pos, identity, rgba);
	mjv_connector(cylinder, mjGEOM_CYLINDER, width, from, to);
	cylinder->objtype = mjOBJ_UNKNOWN;
	cylinder->objid = -1;
	cylinder->category = mjCAT_DECOR;
	cylinder->matid = -1;
	cylinder->segid = -1;
	cylinder->emission = 0.25f;
	cylinder->specular = 0.25f;
	cylinder->shininess = 0.40f;
	cylinder->reflectance = 0.0f;
}

//------------------------------------------------------------------------------
void addArrowFromEndpoint(
	const Vector3d& endpoint,
	const Vector3d& outward_direction,
	const double length,
	const double width,
	const float rgba[4]) {
	const double direction_norm = outward_direction.norm();
	if (direction_norm < 1e-6 || g_scene.ngeom >= g_scene.maxgeom) {
		return;
	}

	const Vector3d unit_direction = outward_direction / direction_norm;
	const Vector3d connector_to_point = endpoint + 2.0 * length * unit_direction;
	const mjtNum identity[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
	const mjtNum zero_size[3] = {0.0, 0.0, 0.0};
	const mjtNum zero_pos[3] = {0.0, 0.0, 0.0};
	const mjtNum from[3] = {endpoint.x(), endpoint.y(), endpoint.z()};
	const mjtNum to[3] = {
		connector_to_point.x(),
		connector_to_point.y(),
		connector_to_point.z()};

	mjvGeom* arrow = &g_scene.geoms[g_scene.ngeom++];
	mjv_initGeom(arrow, mjGEOM_ARROW, zero_size, zero_pos, identity, rgba);
	mjv_connector(arrow, mjGEOM_ARROW, width, from, to);
	arrow->objtype = mjOBJ_UNKNOWN;
	arrow->objid = -1;
	arrow->category = mjCAT_DECOR;
	arrow->matid = -1;
	arrow->segid = -1;
	arrow->emission = 0.25f;
	arrow->specular = 0.25f;
	arrow->shininess = 0.40f;
	arrow->reflectance = 0.0f;
}

//------------------------------------------------------------------------------
void addLinearDirectionArrowheads(
	const Vector3d& center,
	const Vector3d& direction,
	const double length,
	const double width,
	const float rgba[4]) {
	const double direction_norm = direction.norm();
	if (direction_norm < 1e-6) {
		return;
	}

	const Vector3d unit_direction = direction / direction_norm;
	const double half_length = 0.5 * length;
	const double arrowhead_length = std::min(0.115, 0.24 * length);
	const Vector3d positive_tip = center + half_length * unit_direction;
	const Vector3d negative_tip = center - half_length * unit_direction;

	addArrowFromEndpoint(
		positive_tip,
		unit_direction,
		arrowhead_length,
		width,
		rgba);
	addArrowFromEndpoint(
		negative_tip,
		-unit_direction,
		arrowhead_length,
		width,
		rgba);
}

//------------------------------------------------------------------------------
void addCircularArrowAroundDirection(
	const Vector3d& center,
	const Vector3d& direction,
	const double width,
	const float rgba[4]) {
	const double direction_norm = direction.norm();
	if (direction_norm < 1e-6) {
		return;
	}

	constexpr int segment_count = 24;
	constexpr double pi = 3.14159265358979323846;
	constexpr double arc_length = 2.0 * pi / 3.0;
	constexpr double arc_rotation = -0.75 * pi;
	constexpr double arc_start = 0.5 * (pi - arc_length) + arc_rotation;
	const double radius = 0.105;
	const double ring_width = std::max(0.70 * width, 0.0055);
	const double arrow_length = 0.055;
	const Vector3d unit_direction = direction / direction_norm;

	Vector3d reference = Vector3d::UnitZ();
	if (std::abs(unit_direction.dot(reference)) > 0.9) {
		reference = Vector3d::UnitX();
	}
	const Vector3d radial_axis = unit_direction.cross(reference).normalized();
	const Vector3d tangent_axis = unit_direction.cross(radial_axis).normalized();
	const auto arc_point = [&](const double theta) {
		return center + radius *
			(std::cos(theta) * radial_axis + std::sin(theta) * tangent_axis);
	};

	for (int segment = 0; segment < segment_count; ++segment) {
		const double theta0 =
			arc_start + arc_length * static_cast<double>(segment) /
							static_cast<double>(segment_count);
		const double theta1 =
			arc_start + arc_length * static_cast<double>(segment + 1) /
							static_cast<double>(segment_count);
		const Vector3d point0 = arc_point(theta0);
		const Vector3d point1 = arc_point(theta1);
		const Vector3d segment_center = 0.5 * (point0 + point1);
		const Vector3d segment_direction = point1 - point0;
		addDirectionCylinder(
			segment_center,
			segment_direction,
			segment_direction.norm(),
			ring_width,
			rgba);
	}

	const double arc_step = arc_length / static_cast<double>(segment_count);
	const Vector3d start_point = arc_point(arc_start);
	const Vector3d next_start_point = arc_point(arc_start + arc_step);
	const Vector3d end_point = arc_point(arc_start + arc_length);
	const Vector3d previous_end_point = arc_point(arc_start + arc_length - arc_step);
	addArrowFromEndpoint(
		start_point,
		start_point - next_start_point,
		arrow_length,
		ring_width,
		rgba);
	addArrowFromEndpoint(
		end_point,
		end_point - previous_end_point,
		arrow_length,
		ring_width,
		rgba);
}

//------------------------------------------------------------------------------
void addInitialSingularityDirections() {
	if (!g_show_initial_singularity_directions.load()) {
		return;
	}

	Vector3d start;
	vector<DisplaySingularityDirection> directions;
	{
		lock_guard<mutex> lock(mutex_robot);
		start = display_initial_singularity_position;
		directions = display_initial_singularity_directions;
	}

	for (const auto& direction : directions) {
		addDirectionCylinder(
			start,
			direction.direction,
			direction.length,
			direction.width,
			direction.rgba.data());
		if (direction.draw_linear_arrowheads) {
			addLinearDirectionArrowheads(
				start,
				direction.direction,
				direction.length,
				direction.width,
				direction.rgba.data());
		}
		if (direction.draw_angular_circular_arrow) {
			addCircularArrowAroundDirection(
				start,
				direction.direction,
				direction.width,
				direction.rgba.data());
		}
	}
}

//------------------------------------------------------------------------------
void updateInitialSingularityDirections(
	const Vector3d& start,
	const vector<SaiPrimitives::Singularity>& singularities) {
	vector<DisplaySingularityDirection> directions;
	int type_1_count = 0;
	int type_2_count = 0;

	for (const auto& singularity : singularities) {
		DisplaySingularityDirection display_direction;
		bool valid_direction = false;

		if (singularity.type == SaiPrimitives::TYPE_1_SINGULARITY &&
			singularity.u.size() >= 3) {
			display_direction.direction = singularity.u.head<3>();
			display_direction.rgba = {1.0f, 0.04f, 0.02f, 1.0f};
			display_direction.length = 0.65;
			display_direction.width = 0.010;
			display_direction.draw_linear_arrowheads = true;
			valid_direction = display_direction.direction.norm() > 1e-6;
			if (valid_direction) {
				++type_1_count;
			}
		} else if (singularity.type == SaiPrimitives::TYPE_2_SINGULARITY &&
				   singularity.u.size() >= 6) {
			display_direction.direction = singularity.u.tail<3>();
			display_direction.rgba = {0.04f, 0.88f, 0.18f, 1.0f};
			display_direction.length = 0.58;
			display_direction.width = 0.009;
			display_direction.draw_angular_circular_arrow = true;
			valid_direction = display_direction.direction.norm() > 1e-6;
			if (valid_direction) {
				++type_2_count;
			}
		}

		if (valid_direction) {
			directions.push_back(display_direction);
			if (directions.size() == 2) {
				break;
			}
		}
	}

	{
		lock_guard<mutex> lock(mutex_robot);
		display_initial_singularity_position = start;
		display_initial_singularity_directions = directions;
	}

	cout << "Initial singular directions after one controller cycle: "
		 << "active singularities=" << singularities.size()
		 << ", rendered cylinders=" << directions.size()
		 << ", type 1 rendered=" << type_1_count
		 << ", type 2 rendered=" << type_2_count
		 << endl;
	const ios::fmtflags old_flags = cout.flags();
	const streamsize old_precision = cout.precision();
	cout << fixed << setprecision(8);
	for (size_t i = 0; i < singularities.size(); ++i) {
		const auto& singularity = singularities[i];
		cout << "  singularity " << i << " ";
		if (singularity.type == SaiPrimitives::TYPE_1_SINGULARITY) {
			cout << "TYPE_1";
		} else if (singularity.type == SaiPrimitives::TYPE_2_SINGULARITY) {
			cout << "TYPE_2";
		} else {
			cout << "NO_SINGULARITY";
		}
		cout << " sigma=" << singularity.sigma
			 << " lambda=" << singularity.lambda
			 << endl;
	}
	cout.flags(old_flags);
	cout.precision(old_precision);
}

MatrixXd singularVsKinematicHessianV(
	shared_ptr<SaiModel::SaiModel> robot,
	const string& link_name,
	const Affine3d& compliant_frame,
	const vector<SaiPrimitives::Singularity>& singularities) {
	const int dof = robot->dof();
	const int max_singularities = 6;
	MatrixXd singular_vs_hessian_vs = MatrixXd::Constant(
		6, max_singularities, std::numeric_limits<double>::quiet_NaN());

	robot->updateModel(true);
	const vector<MatrixXd> kinematic_hessian =
		robot->getJacobianDerivative(
			link_name, compliant_frame.translation());
	if (kinematic_hessian.size() != static_cast<size_t>(dof) ||
		kinematic_hessian.empty()) {
		return singular_vs_hessian_vs;
	}

	const int task_dim = kinematic_hessian[0].rows();
	if (task_dim != singular_vs_hessian_vs.rows() ||
		kinematic_hessian[0].cols() != dof) {
		return singular_vs_hessian_vs;
	}

	const int num_singularities = std::min(
		static_cast<int>(singularities.size()), max_singularities);
	for (int i = 0; i < num_singularities; ++i) {
		const VectorXd& v_s = singularities[i].v;
		if (v_s.size() != dof) {
			continue;
		}

		VectorXd value = VectorXd::Zero(task_dim);
		for (int j = 0; j < dof; ++j) {
			value += v_s(j) * (kinematic_hessian[j] * v_s);
		}
		singular_vs_hessian_vs.col(i) = value;
	}

	return singular_vs_hessian_vs;
}

void printSingularVsKinematicHessianV(
	const MatrixXd& singular_vs_hessian_vs,
	const vector<SaiPrimitives::Singularity>& singularities) {
	const ios::fmtflags old_flags = cout.flags();
	const streamsize old_precision = cout.precision();
	cout << fixed << setprecision(8);
	if (singularities.empty()) {
		cout << "Initial v_s^T H(q) v_s: no active singular directions"
			 << endl;
	} else {
		const int num_singularities = std::min(
			static_cast<int>(singularities.size()),
			static_cast<int>(singular_vs_hessian_vs.cols()));
		for (int i = 0; i < num_singularities; ++i) {
			const auto& singularity = singularities[i];
			cout << "Initial v_s^T H(q) v_s [" << i << "] ";
			if (singularity.type == SaiPrimitives::TYPE_1_SINGULARITY) {
				cout << "TYPE_1";
			} else if (singularity.type == SaiPrimitives::TYPE_2_SINGULARITY) {
				cout << "TYPE_2";
			} else {
				cout << "NO_SINGULARITY";
			}
			cout << " sigma=" << singularity.sigma
				 << " lambda=" << singularity.lambda
				 << ": " << singular_vs_hessian_vs.col(i).transpose()
				 << endl;
		}
	}
	cout.flags(old_flags);
	cout.precision(old_precision);
}

//------------------------------------------------------------------------------
vector<SaiPrimitives::Singularity> classifyInitialSingularities(
	shared_ptr<SaiModel::SaiModel> robot) {
	robot->updateModel(true);
	const int dof = robot->dof();
	const string link_name = "end-effector";
	const Affine3d compliant_frame = Affine3d(Translation3d(Vector3d::Zero()));

	auto motion_force_task = make_unique<SaiPrimitives::MotionForceTask>(
		robot, link_name, compliant_frame);
	motion_force_task->setSingularityHandlingGains(15, 15);
	motion_force_task->setDynamicDecouplingType(SaiPrimitives::FULL_DYNAMIC_DECOUPLING);
	motion_force_task->getSingularityHandler().setType2Velocity(2 * M_PI);
	motion_force_task->disableInternalOtg();
	motion_force_task->enableVelocitySaturation(0.3, M_PI / 3);

	MatrixXd N_prec = MatrixXd::Identity(dof, dof);
	motion_force_task->updateTaskModel(N_prec);
	return motion_force_task->getSingularityHandler().getActiveSingularities();
}

//------------------------------------------------------------------------------
void printInitialSingularities(
	const Vector3d& start,
	const vector<SaiPrimitives::Singularity>& singularities) {
	cout << fixed << setprecision(8);
	cout << "Initial end-effector position: " << start.transpose() << endl;
	cout << "Classified singularities: " << singularities.size() << endl;

	for (size_t i = 0; i < singularities.size(); ++i) {
		const auto& singularity = singularities[i];
		cout << "Singularity " << i << ": ";
		if (singularity.type == SaiPrimitives::TYPE_1_SINGULARITY) {
			cout << "TYPE_1";
		} else if (singularity.type == SaiPrimitives::TYPE_2_SINGULARITY) {
			cout << "TYPE_2";
		} else {
			cout << "NO_SINGULARITY";
		}
		cout << ", sigma=" << singularity.sigma
			 << ", lambda=" << singularity.lambda << endl;
		cout << "  u: " << singularity.u.transpose() << endl;
		if (singularity.u.size() >= 3) {
			const Vector3d linear = singularity.u.head<3>();
			cout << "  linear head<3>: " << linear.transpose();
			if (linear.norm() > 1e-6) {
				cout << " | normalized: " << linear.normalized().transpose();
			}
			cout << endl;
		}
		if (singularity.u.size() >= 6) {
			const Vector3d angular = singularity.u.tail<3>();
			cout << "  angular tail<3>: " << angular.transpose();
			if (angular.norm() > 1e-6) {
				cout << " | normalized: " << angular.normalized().transpose();
			}
			cout << endl;
		}
	}
}

//------------------------------------------------------------------------------
void addSceneLight(
	const int type,
	const float pos[3],
	const float dir[3],
	const float ambient[3],
	const float diffuse[3],
	const float specular[3],
	const bool cast_shadow) {
	if (g_scene.nlight >= mjMAXLIGHT) {
		return;
	}

	mjvLight& light = g_scene.lights[g_scene.nlight++];
	light = mjvLight();
	for (int i = 0; i < 3; ++i) {
		light.pos[i] = pos[i];
		light.dir[i] = dir[i];
		light.ambient[i] = ambient[i];
		light.diffuse[i] = diffuse[i];
		light.specular[i] = specular[i];
	}
	light.type = type;
	light.texid = -1;
	light.attenuation[0] = 1.0f;
	light.attenuation[1] = 0.02f;
	light.attenuation[2] = 0.002f;
	light.cutoff = 90.0f;
	light.exponent = 1.0f;
	light.headlight = 0;
	light.castshadow = cast_shadow ? 1 : 0;
	light.bulbradius = 0.05f;
	light.intensity = 0.65f;
	light.range = 12.0f;
}

//------------------------------------------------------------------------------
void renderMujocoFrame(mjData* data) {
	mj_forward(g_mujoco_model, data);
	mjv_updateScene(
		g_mujoco_model,
		data,
		&g_option,
		nullptr,
		&g_camera,
		mjCAT_ALL,
		&g_scene);
	g_scene.flags[mjRND_SKYBOX] = 0;
	g_scene.flags[mjRND_CULL_FACE] = 0;
	applyMetallicRobotMaterial();
	addGrayBackdrop();
	addCheckerboardFloor();
	addTaskFrames();
	addInitialSingularityDirections();

	const float top_pos[3] = {0.0f, 0.0f, 6.0f};
	const float top_dir[3] = {0.15f, -0.25f, -1.0f};
	const float key_ambient[3] = {0.06f, 0.06f, 0.06f};
	const float key_diffuse[3] = {0.45f, 0.45f, 0.42f};
	const float key_specular[3] = {0.28f, 0.28f, 0.26f};
	addSceneLight(mjLIGHT_DIRECTIONAL, top_pos, top_dir, key_ambient, key_diffuse, key_specular, true);

	const float fill_pos[3] = {-2.0f, 2.5f, 2.5f};
	const float fill_dir[3] = {0.5f, -0.6f, -0.4f};
	const float fill_ambient[3] = {0.03f, 0.03f, 0.035f};
	const float fill_diffuse[3] = {0.20f, 0.22f, 0.26f};
	const float fill_specular[3] = {0.14f, 0.15f, 0.16f};
	addSceneLight(mjLIGHT_DIRECTIONAL, fill_pos, fill_dir, fill_ambient, fill_diffuse, fill_specular, false);

	const float rim_pos[3] = {2.5f, -3.0f, 3.0f};
	const float rim_dir[3] = {-0.6f, 0.7f, -0.5f};
	const float rim_ambient[3] = {0.01f, 0.01f, 0.01f};
	const float rim_diffuse[3] = {0.24f, 0.25f, 0.26f};
	const float rim_specular[3] = {0.22f, 0.22f, 0.22f};
	addSceneLight(mjLIGHT_DIRECTIONAL, rim_pos, rim_dir, rim_ambient, rim_diffuse, rim_specular, false);
}
