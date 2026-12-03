/*
 * MuJoCo startup preview for the Panda type 1 singularity example.
 * Shows the current control frame, the commanded goal frames, and ghosted
 * Panda configurations reaching toward those goals.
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
#include <math.h>
#include <map>
#include <signal.h>
#include <system_error>

#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "SaiModel.h"
#include "SaiSimulation.h"
#include "tasks/JointHandler.h"
#include "tasks/JointTask.h"
#include "tasks/MotionForceTask.h"
#include "timer/LoopTimer.h"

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

struct PandaVisualMeshPart {
	string filename;
	string material_name;
	array<double, 4> rgba = {0.8, 0.8, 0.8, 1.0};
};

struct DisplayJointAxis {
	int joint_id = -1;
	int arm_joint_index = -1;
	Vector3d center = Vector3d::Zero();
	Vector3d direction = Vector3d::UnitZ();
	Vector3d visual_offset = Vector3d::Zero();
};

const string world_file = "${EXAMPLE_18_FOLDER}/world.urdf";
const string robot_file =
	"${SAI_MODEL_URDF_FOLDER}/panda/panda_arm_gripper.urdf";
const string robot_name = "PANDA";  // name in the world file

// ui torques and control torques
VectorXd ui_torques;
VectorXd control_torques;
VectorXd display_q;
Vector3d display_ee_position = Vector3d::Zero();
Matrix3d display_ee_orientation = Matrix3d::Identity();
Vector3d display_goal_position = Vector3d::Zero();
Matrix3d display_goal_orientation = Matrix3d::Identity();
bool display_task_frames_valid = false;
Vector3d display_singularity_position = Vector3d::Zero();
vector<DisplaySingularityDirection> display_singularity_directions;
vector<VectorXd> display_right_singular_vectors;
Vector3d display_preview_control_position = Vector3d::Zero();
Matrix3d display_preview_control_orientation = Matrix3d::Identity();
vector<Vector3d> display_preview_goal_positions;
vector<VectorXd> display_preview_ghost_qs;

// mutex for global variables between different threads
mutex mutex_torques;
mutex mutex_robot;

// MuJoCo visualization globals
mjModel* g_mujoco_model = nullptr;
mjvCamera g_camera;
mjvOption g_option;
mjvScene g_scene;
mjrContext g_context;
vector<mjData*> g_preview_ghost_data;
vector<array<float, 4>> g_preview_ghost_rgba;

bool g_button_left = false;
bool g_button_middle = false;
bool g_button_right = false;
double g_lastx = 0.0;
double g_lasty = 0.0;
atomic_bool g_show_singularity_directions{true};
atomic_bool g_show_goal_preview{true};
atomic_bool g_show_task_frames{true};
atomic_bool g_show_joint_axes{false};
atomic_bool g_show_right_singular_vector_axes{false};

enum State {
	POSTURE = 0,
	MOTION
};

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
VectorXd pandaType1Posture(const VectorXd& initial_q);
Affine3d pandaType1CompliantFrame();
void configurePandaType1MotionTask(
	SaiPrimitives::MotionForceTask& motion_force_task);
vector<Vector3d> pandaType1CommandedGoalOffsets();
void configureStartPreview(
	shared_ptr<SaiModel::SaiModel> robot,
	const VectorXd& initial_q,
	const string& robot_urdf);
vector<VectorXd> simulatePreviewGhostConfigurations(
	const string& robot_urdf,
	const VectorXd& initial_q,
	const vector<Vector3d>& goal_positions);
void createPreviewGhostData();
void clearPreviewGhostData();
string createFixedGripperCompatibleUrdf(const string& source_urdf);
map<string, vector<PandaVisualMeshPart>> createMujocoMeshCopies(
	const filesystem::path& source_mesh_root,
	const filesystem::path& output_meshdir);
vector<PandaVisualMeshPart> writeSanitizedObj(const filesystem::path& source_obj,
											  const filesystem::path& output_meshdir);
map<string, array<double, 4>> readMtlMaterialColors(const filesystem::path& mtl_file);
void replacePandaVisualBlocks(
	string& xml,
	const map<string, vector<PandaVisualMeshPart>>& visual_mesh_parts);
string buildPandaVisualBlock(
	const string& original_block,
	const PandaVisualMeshPart& mesh_part);
string stripObjNormalIndex(const string& token);
string sanitizedIdentifier(const string& text);
string xmlAttributeEscape(const string& text);
void replaceAll(string& text, const string& from, const string& to);
void removeXmlBlocks(string& text, const string& tag_name);
void configureLighting(mjModel* model);
void addGrayBackdrop();
void addCheckerboardFloor();
void addCoordinateFrame(
	const Vector3d& position,
	const Matrix3d& orientation,
	const double length,
	const double width,
	const double alpha);
void addGoalPreviewFrames();
void addGhostConfigurations();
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
vector<DisplayJointAxis> collectPandaJointAxes(const mjData* data);
void applyCoincidentAxisOffsets(
	vector<DisplayJointAxis>& axes,
	const double offset_step);
bool areCoincidentAxes(
	const DisplayJointAxis& first,
	const DisplayJointAxis& second);
Vector3d jointAxisOffsetDirection(const Vector3d& axis_direction);
void addDashedJointAxes(const mjData* data);
void addRightSingularVectorJointAxes(const mjData* data);
void addSingularityDirections();
void updateSingularityDirections(
	const Vector3d& start,
	const vector<SaiPrimitives::Singularity>& singularities,
	const bool print_summary);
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
	SaiModel::URDF_FOLDERS["EXAMPLE_18_FOLDER"] =
		string(EXAMPLES_FOLDER) + "/18-panda_singularity";
	cout << "Loading URDF world model file: " << world_file << endl;

	// set up signal handler
	signal(SIGABRT, &sighandler);
	signal(SIGTERM, &sighandler);
	signal(SIGINT, &sighandler);

	// load simulation world
	auto sim = make_shared<SaiSimulation::SaiSimulation>(world_file);
	const string fixed_gripper_robot_file =
		createFixedGripperCompatibleUrdf(SaiModel::ReplaceUrdfPathPrefix(robot_file));
	VectorXd init_q = sim->getJointPositions(robot_name);
	init_q = pandaType1Posture(init_q);
	if (argc > 2 && string(argv[1]) == "--print-initial-singularities") {
		if (argc != init_q.size() + 2) {
			cerr << "Usage: " << argv[0]
				 << " --print-initial-singularities [q1 q2 ... q" << init_q.size()
				 << "]" << endl;
			return 1;
		}
		for (int i = 0; i < init_q.size(); ++i) {
			init_q(i) = stod(argv[i + 2]);
		}
	}
	init_q <<     0.0,
   -0.7853981633974483,
    0.0,
   -2.356194490192345,
    0.0,
    1.5707963267948966,
    0.7853981633974483;
	sim->setJointPositions(robot_name, init_q);

	// load robots
	auto robot = make_shared<SaiModel::SaiModel>(fixed_gripper_robot_file, false);
	robot->setQ(sim->getJointPositions(robot_name));
	robot->updateModel(true);

	// intitialize global torques variables
	ui_torques = VectorXd::Zero(robot->dof());
	control_torques = VectorXd::Zero(robot->dof());
	display_q = robot->q();
	const Affine3d compliant_frame = pandaType1CompliantFrame();
	const Vector3d task_pos_in_link = compliant_frame.translation();
	display_ee_position = robot->positionInWorld("end-effector", task_pos_in_link);
	display_ee_orientation =
		robot->rotationInWorld("end-effector", compliant_frame.rotation());
	display_goal_position = display_ee_position;
	display_goal_orientation = display_ee_orientation;
	display_task_frames_valid = true;

	const bool print_initial_singularities =
		argc > 1 && string(argv[1]) == "--print-initial-singularities";
	const bool check_mujoco_load =
		argc > 1 && string(argv[1]) == "--check-mujoco-load";
	const bool check_start_preview =
		argc > 1 && string(argv[1]) == "--check-start-preview";

	if (print_initial_singularities) {
		const auto singularities = classifyInitialSingularities(robot);
		printInitialSingularities(
			robot->positionInWorld("end-effector", task_pos_in_link),
			singularities);
		return 0;
	}

	if (check_mujoco_load) {
		char mujoco_error[1024] = "";
		mjModel* check_model =
			mj_loadXML(fixed_gripper_robot_file.c_str(), nullptr, mujoco_error, sizeof(mujoco_error));
		if (!check_model) {
			cerr << "Failed to load MuJoCo model: " << mujoco_error << endl;
			return 1;
		}
		map<string, int> geom_color_counts;
		for (int geom_id = 0; geom_id < check_model->ngeom; ++geom_id) {
			const float* rgba = check_model->geom_rgba + 4 * geom_id;
			ostringstream color_stream;
			color_stream << fixed << setprecision(3)
						 << rgba[0] << " "
						 << rgba[1] << " "
						 << rgba[2] << " "
						 << rgba[3];
			geom_color_counts[color_stream.str()]++;
		}
		cout << "MuJoCo model loaded successfully: " << fixed_gripper_robot_file
			 << " (meshes=" << check_model->nmesh
			 << ", geoms=" << check_model->ngeom
			 << ", materials=" << check_model->nmat
			 << ", geom_colors=" << geom_color_counts.size() << ")" << endl;
		mj_deleteModel(check_model);
		return 0;
	}

	configureStartPreview(robot, init_q, fixed_gripper_robot_file);
	if (check_start_preview) {
		cout << "Startup preview check complete." << endl;
		return 0;
	}

	cout << "Loading MuJoCo robot model file: " << fixed_gripper_robot_file << endl;
	char mujoco_error[1024] = "";
	g_mujoco_model =
		mj_loadXML(fixed_gripper_robot_file.c_str(), nullptr, mujoco_error, sizeof(mujoco_error));
	if (!g_mujoco_model) {
		cerr << "Failed to load MuJoCo model: " << mujoco_error << endl;
		return 1;
	}
	configureLighting(g_mujoco_model);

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
		glfwCreateWindow(1400, 900, "Panda type 1 start preview - MuJoCo", nullptr, nullptr);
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
	createPreviewGhostData();

	g_camera.azimuth = 135.0;
	g_camera.elevation = -25.0;
	g_camera.distance = 4.8;
	g_camera.lookat[0] = 0.65;
	g_camera.lookat[1] = 0.0;
	g_camera.lookat[2] = 0.95;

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
									 ? "PAUSED | Space starts | G preview | S singular dir | F frames | J joint axes | V Vs axes | ESC exits"
									 : "RUNNING | Space pauses | G preview | S singular dir | F frames | J joint axes | V Vs axes | ESC exits";
		mjr_overlay(
			mjFONT_NORMAL,
			mjGRID_TOPLEFT,
			viewport,
			"Panda type 1 start preview",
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

	clearPreviewGhostData();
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
	const Affine3d compliant_frame = pandaType1CompliantFrame();
	const Vector3d pos_in_link = compliant_frame.translation();

	// Full motion force task
	auto motion_force_task = make_unique<SaiPrimitives::MotionForceTask>(
		robot, link_name, compliant_frame);
	configurePandaType1MotionTask(*motion_force_task);

	// // Partial motion force task
	// vector<Vector3d> controlled_directions_translation = {
	// 	Vector3d::UnitX(), Vector3d::UnitY(), Vector3d::UnitZ()};
	// vector<Vector3d> controlled_directions_rotation = {};
	// auto motion_force_task = make_shared<SaiPrimitives::MotionForceTask>(
	// 	robot, link_name, controlled_directions_translation,
	// 	controlled_directions_rotation);

	VectorXd motion_force_task_torques = VectorXd::Zero(dof);

	// no gains setting here, using the default task values
	Vector3d initial_position = motion_force_task->getCurrentPosition();

	// joint task to control the redundancy
	// using default gains and interpolation settings
	auto joint_task = make_unique<SaiPrimitives::JointTask>(robot);
	joint_task->setGains(100, 20);
	joint_task->enableVelocitySaturation(M_PI / 3);
	VectorXd joint_task_torques = VectorXd::Zero(dof);

	VectorXd initial_q = robot->q();
	VectorXd q_des = pandaType1Posture(initial_q);
	joint_task->setGoalPosition(q_des);

	vector<Vector3d> desired_offsets;
	for (const Vector3d& commanded_offset : pandaType1CommandedGoalOffsets()) {
		desired_offsets.push_back(commanded_offset);
		desired_offsets.push_back(Vector3d::Zero());
	}
	vector<double> t_wait = {5, 5};
	double prev_time = 0.0;
	int cnt = 0;
	const int max_cnt = static_cast<int>(desired_offsets.size());

	int state = MOTION;
	bool integrator_on = false;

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
		const Vector3d ee_pos =
			robot->positionInWorld(link_name, pos_in_link);
		const Matrix3d ee_ori =
			robot->rotationInWorld(link_name, compliant_frame.rotation());
		{
			lock_guard<mutex> lock(mutex_robot);
			display_q = robot->q();
			display_ee_position = ee_pos;
			display_ee_orientation = ee_ori;
			display_goal_position = motion_force_task->getGoalPosition();
			display_goal_orientation = motion_force_task->getGoalOrientation();
			display_task_frames_valid = true;
		}

		if (capture_initial_singularities) {
			N_prec = MatrixXd::Identity(dof, dof);
			{
				lock_guard<mutex> lock(mutex_robot);
				motion_force_task->updateTaskModel(N_prec);
			}
			const Vector3d current_control_position =
				motion_force_task->getCurrentPosition();
			const Matrix3d current_control_orientation =
				motion_force_task->getCurrentOrientation();
			{
				lock_guard<mutex> lock(mutex_robot);
				display_ee_position = current_control_position;
				display_ee_orientation = current_control_orientation;
				display_goal_position = motion_force_task->getGoalPosition();
				display_goal_orientation = motion_force_task->getGoalOrientation();
				display_task_frames_valid = true;
			}
			updateSingularityDirections(
				current_control_position,
				motion_force_task->getSingularityHandler().getActiveSingularities(),
				true);
			g_initial_singularity_capture_pending = false;
			g_simulation_paused = true;
			lock_guard<mutex> lock(mutex_torques);
			control_torques.setZero();
			continue;
		}

		if (state == POSTURE) {
			N_prec = MatrixXd::Identity(dof, dof);
			joint_task->updateTaskModel(N_prec);
			joint_task->setGains(200, 20, 20);

			if (joint_task->goalPositionReached(1e0) && !integrator_on) {
				cout << "Turning on posture integrator" << endl;
				joint_task->resetIntegrators();
				joint_task->setGains(400, 20, 1000);
				integrator_on = true;
			}

			{
				lock_guard<mutex> lock(mutex_torques);
				control_torques = joint_task->computeTorques();
			}

			if (joint_task->goalPositionReached(5e-2)) {
				cout << "Posture to Motion" << endl;
				state = MOTION;

				joint_task->reInitializeTask();
				joint_task->disableInternalOtg();
				joint_task->enableVelocitySaturation(M_PI / 3);
				joint_task->setGains(100, 20, 0);
				joint_task->resetIntegrators();

				motion_force_task->reInitializeTask();
				joint_task->reInitializeTask();

				initial_position = ee_pos;
			}
			continue;
		}

		// update tasks model. Order is important to define the hierarchy
		N_prec = MatrixXd::Identity(dof, dof);
		{
			lock_guard<mutex> lock(mutex_robot);
			motion_force_task->updateTaskModel(N_prec);
		}
		const Vector3d current_control_position =
			motion_force_task->getCurrentPosition();
		const Matrix3d current_control_orientation =
			motion_force_task->getCurrentOrientation();
		{
			lock_guard<mutex> lock(mutex_robot);
			display_ee_position = current_control_position;
			display_ee_orientation = current_control_orientation;
			display_goal_position = motion_force_task->getGoalPosition();
			display_goal_orientation = motion_force_task->getGoalOrientation();
			display_task_frames_valid = true;
		}
		updateSingularityDirections(
			current_control_position,
			motion_force_task->getSingularityHandler().getActiveSingularities(),
			false);
		N_prec = motion_force_task->getTaskAndPreviousNullspace();
		// after each task, need to update the nullspace
		// of the previous tasks in order to garantee
		// the dyamic consistency

		joint_task->updateTaskModel(N_prec);

		if (time - prev_time > t_wait[cnt % 2]) {
			motion_force_task->setGoalPosition(initial_position + desired_offsets[cnt]);
			++cnt;
			prev_time = time;
			if (cnt == max_cnt) {
				cnt = max_cnt - 1;
			}
		}
		motion_force_task->setGoalLinearVelocity(Vector3d::Zero());
		motion_force_task->setGoalLinearAcceleration(Vector3d::Zero());

		motion_force_task_torques = motion_force_task->computeTorques();
		joint_task_torques = joint_task->computeTorques();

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
		const bool show = !g_show_singularity_directions.load();
		g_show_singularity_directions = show;
		cout << "Current singular directions "
			 << (show ? "shown." : "hidden.") << endl;
	}
	if (action == GLFW_PRESS && key == GLFW_KEY_F) {
		const bool show = !g_show_task_frames.load();
		g_show_task_frames = show;
		cout << "End-effector and goal frames "
			 << (show ? "shown." : "hidden.") << endl;
	}
	if (action == GLFW_PRESS && key == GLFW_KEY_G) {
		const bool show = !g_show_goal_preview.load();
		g_show_goal_preview = show;
		cout << "Startup goal preview "
			 << (show ? "shown." : "hidden.") << endl;
	}
	if (action == GLFW_PRESS && key == GLFW_KEY_J) {
		const bool show = !g_show_joint_axes.load();
		g_show_joint_axes = show;
		cout << "Dashed joint axes "
			 << (show ? "shown." : "hidden.") << endl;
	}
	if (action == GLFW_PRESS && key == GLFW_KEY_V) {
		const bool show = !g_show_right_singular_vector_axes.load();
		g_show_right_singular_vector_axes = show;
		cout << "Current right singular vector joint axes "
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
VectorXd pandaType1Posture(const VectorXd& initial_q) {
	return initial_q;
}

//------------------------------------------------------------------------------
Affine3d pandaType1CompliantFrame() {
	Affine3d compliant_frame = Affine3d::Identity();
	compliant_frame.translation() = Vector3d::Zero();
	compliant_frame.linear() =
		AngleAxisd(-M_PI / 4.0, Vector3d::UnitZ()).toRotationMatrix();
	return compliant_frame;
}

//------------------------------------------------------------------------------
void configurePandaType1MotionTask(
	SaiPrimitives::MotionForceTask& motion_force_task) {
	motion_force_task.setPosControlGains(200, 20, 0);
	motion_force_task.setOriControlGains(200, 20, 0);
	motion_force_task.disableInternalOtg();
	motion_force_task.enableVelocitySaturation();
	motion_force_task.setSingularityHandlingBound(5e-2);
	motion_force_task.getSingularityHandler().setType1Tol(5e-2);
	motion_force_task.getSingularityHandler().setType1Velocity(M_PI, M_PI);
	motion_force_task.getSingularityHandler().setType2Velocity(M_PI);
	motion_force_task.getSingularityHandler().setType2RampFactor(2);
	motion_force_task.setSingularityHandlingGains(15, 15);
	motion_force_task.setBoundedInertiaEstimateThreshold(0.15, 0.15);
}

//------------------------------------------------------------------------------
vector<Vector3d> pandaType1CommandedGoalOffsets() {
	return {
		Vector3d(1.0, 0.0, 0.0),
		Vector3d(0.0, 1.0, 0.0),
		Vector3d(0.0, -1.0, 0.0),
		Vector3d(0.0, 0.0, 1.0)};
}

//------------------------------------------------------------------------------
void configureStartPreview(
	shared_ptr<SaiModel::SaiModel> robot,
	const VectorXd& initial_q,
	const string& robot_urdf) {
	const string link_name = "end-effector";
	const Affine3d compliant_frame = pandaType1CompliantFrame();
	robot->setQ(initial_q);
	robot->setDq(VectorXd::Zero(initial_q.size()));
	robot->updateModel(true);

	auto preview_task = make_unique<SaiPrimitives::MotionForceTask>(
		robot, link_name, compliant_frame);
	configurePandaType1MotionTask(*preview_task);
	const Vector3d control_position = preview_task->getCurrentPosition();
	const Matrix3d control_orientation = preview_task->getCurrentOrientation();
	const vector<Vector3d> commanded_offsets = pandaType1CommandedGoalOffsets();
	vector<Vector3d> goal_positions;
	goal_positions.reserve(commanded_offsets.size());

	for (const Vector3d& offset : commanded_offsets) {
		const Vector3d goal_position = control_position + offset;
		goal_positions.push_back(goal_position);
	}
	vector<VectorXd> ghost_qs =
		simulatePreviewGhostConfigurations(robot_urdf, initial_q, goal_positions);

	{
		lock_guard<mutex> lock(mutex_robot);
		display_preview_control_position = control_position;
		display_preview_control_orientation = control_orientation;
		display_preview_goal_positions = goal_positions;
		display_preview_ghost_qs = ghost_qs;
		display_ee_position = control_position;
		display_ee_orientation = control_orientation;
		display_goal_position = control_position;
		display_goal_orientation = control_orientation;
		display_task_frames_valid = true;
	}

	robot->setQ(initial_q);
	robot->setDq(VectorXd::Zero(initial_q.size()));
	robot->updateModel(true);

	cout << "Startup preview goal frames: " << goal_positions.size()
		 << ", ghost configurations: " << ghost_qs.size() << endl;
}

//------------------------------------------------------------------------------
vector<VectorXd> simulatePreviewGhostConfigurations(
	const string& robot_urdf,
	const VectorXd& initial_q,
	const vector<Vector3d>& goal_positions) {
	vector<VectorXd> ghost_qs;
	if (goal_positions.empty()) {
		return ghost_qs;
	}

	const string link_name = "end-effector";
	const Affine3d compliant_frame = pandaType1CompliantFrame();
	const VectorXd zero_q = VectorXd::Zero(initial_q.size());
	const VectorXd q_des = pandaType1Posture(initial_q);
	constexpr double sim_freq = 2000.0;
	constexpr double control_freq = 1000.0;
	constexpr double rollout_time = 2.5;
	constexpr int sim_substeps = 2;
	const int control_steps = static_cast<int>(rollout_time * control_freq);

	auto preview_sim = make_shared<SaiSimulation::SaiSimulation>(world_file);
	preview_sim->disableJointLimits(robot_name);
	preview_sim->setTimestep(1.0 / sim_freq);

	for (const Vector3d& goal_position : goal_positions) {
		preview_sim->setJointPositions(robot_name, initial_q);
		preview_sim->setJointVelocities(robot_name, zero_q);
		preview_sim->setJointTorques(robot_name, zero_q);

		auto preview_robot =
			make_shared<SaiModel::SaiModel>(robot_urdf, false);
		preview_robot->setQ(preview_sim->getJointPositions(robot_name));
		preview_robot->setDq(preview_sim->getJointVelocities(robot_name));
		preview_robot->updateModel(true);

		auto motion_force_task = make_unique<SaiPrimitives::MotionForceTask>(
			preview_robot, link_name, compliant_frame);
		configurePandaType1MotionTask(*motion_force_task);
		motion_force_task->setGoalPosition(goal_position);
		motion_force_task->setGoalLinearVelocity(Vector3d::Zero());
		motion_force_task->setGoalLinearAcceleration(Vector3d::Zero());

		auto joint_task = make_unique<SaiPrimitives::JointTask>(preview_robot);
		joint_task->setGains(100, 20);
		joint_task->enableVelocitySaturation(M_PI / 3);
		joint_task->setGoalPosition(q_des);

		bool valid_rollout = true;
		for (int step = 0; step < control_steps; ++step) {
			preview_robot->setQ(preview_sim->getJointPositions(robot_name));
			preview_robot->setDq(preview_sim->getJointVelocities(robot_name));
			preview_robot->updateModel(true);

			MatrixXd N_prec =
				MatrixXd::Identity(preview_robot->dof(), preview_robot->dof());
			motion_force_task->updateTaskModel(N_prec);
			N_prec = motion_force_task->getTaskAndPreviousNullspace();
			joint_task->updateTaskModel(N_prec);

			const VectorXd torques =
				motion_force_task->computeTorques() +
				joint_task->computeTorques();
			if (!torques.allFinite()) {
				valid_rollout = false;
				break;
			}

			for (int substep = 0; substep < sim_substeps; ++substep) {
				preview_sim->setJointTorques(robot_name, torques);
				preview_sim->integrate();
			}
		}

		const VectorXd preview_q = preview_sim->getJointPositions(robot_name);
		if (valid_rollout && preview_q.allFinite()) {
			ghost_qs.push_back(preview_q);
		}
	}

	return ghost_qs;
}

//------------------------------------------------------------------------------
void createPreviewGhostData() {
	clearPreviewGhostData();
	if (!g_mujoco_model) {
		return;
	}

	vector<VectorXd> ghost_qs;
	{
		lock_guard<mutex> lock(mutex_robot);
		ghost_qs = display_preview_ghost_qs;
	}

	const vector<array<float, 4>> ghost_colors = {
		{1.0f, 0.25f, 0.18f, 0.24f},
		{0.16f, 0.75f, 0.30f, 0.24f},
		{0.22f, 0.60f, 1.0f, 0.24f},
		{1.0f, 0.78f, 0.12f, 0.24f}};

	for (size_t i = 0; i < ghost_qs.size(); ++i) {
		mjData* ghost_data = mj_makeData(g_mujoco_model);
		if (!ghost_data) {
			continue;
		}
		setMujocoQposFromVector(g_mujoco_model, ghost_data, ghost_qs[i]);
		mj_forward(g_mujoco_model, ghost_data);
		g_preview_ghost_data.push_back(ghost_data);
		g_preview_ghost_rgba.push_back(
			ghost_colors[i % ghost_colors.size()]);
	}
}

//------------------------------------------------------------------------------
void clearPreviewGhostData() {
	for (mjData* ghost_data : g_preview_ghost_data) {
		mj_deleteData(ghost_data);
	}
	g_preview_ghost_data.clear();
	g_preview_ghost_rgba.clear();
}

//------------------------------------------------------------------------------
string createFixedGripperCompatibleUrdf(const string& source_urdf) {
	ifstream input(source_urdf);
	if (!input) {
		throw runtime_error("Failed to open Panda URDF for MuJoCo: " + source_urdf);
	}

	string xml{
		istreambuf_iterator<char>(input),
		istreambuf_iterator<char>()};
	const filesystem::path output_path =
		filesystem::temp_directory_path() / "sai_primitives_18_panda_type1_start_preview_mujoco.urdf";
	const filesystem::path source_meshdir =
		filesystem::absolute(filesystem::path(source_urdf)).parent_path();
	const filesystem::path mujoco_meshdir =
		filesystem::temp_directory_path() / "sai_primitives_18_panda_type1_start_preview_meshes";
	const auto visual_mesh_parts =
		createMujocoMeshCopies(source_meshdir / "meshes" / "visual", mujoco_meshdir);
	const string compiler_block =
		"<compiler meshdir=\"" +
			xmlAttributeEscape(mujoco_meshdir.string()) +
			"\" balanceinertia=\"true\" discardvisual=\"false\" fusestatic=\"false\" strippath=\"false\" />";

	replaceAll(xml, "<joint name=\"finger_joint1\" type=\"prismatic\">",
			   "<joint name=\"finger_joint1\" type=\"fixed\">");
	replaceAll(xml, "<joint name=\"finger_joint2\" type=\"prismatic\">",
			   "<joint name=\"finger_joint2\" type=\"fixed\">");
	removeXmlBlocks(xml, "collision");
	replacePandaVisualBlocks(xml, visual_mesh_parts);
	replaceAll(xml, "meshes/visual/", "");
	replaceAll(
		xml,
		"<compiler meshdir=\"meshes/visual\" balanceinertia=\"true\" discardvisual=\"false\" fusestatic=\"true\"/>",
		compiler_block);
	replaceAll(
		xml,
		"<compiler meshdir=\"meshes/visual\" balanceinertia=\"true\" discardvisual=\"false\" fusestatic=\"true\" />",
		compiler_block);
	if (xml.find("<mujoco>") == string::npos) {
		const size_t robot_tag_start = xml.find("<robot");
		const size_t robot_tag_end = xml.find('>', robot_tag_start);
		if (robot_tag_start == string::npos || robot_tag_end == string::npos) {
			throw runtime_error("Could not find root <robot> tag in: " + source_urdf);
		}

		const string mujoco_block =
			"\n\t<mujoco>\n"
			"\t\t" +
			compiler_block +
			"\n"
			"\t</mujoco>\n";
		xml.insert(robot_tag_end + 1, mujoco_block);
	}

	ofstream output(output_path);
	if (!output) {
		throw runtime_error("Failed to create MuJoCo-compatible URDF: " + output_path.string());
	}
	output << xml;
	return output_path.string();
}

//------------------------------------------------------------------------------
map<string, vector<PandaVisualMeshPart>> createMujocoMeshCopies(
	const filesystem::path& source_mesh_root,
	const filesystem::path& output_meshdir) {
	error_code cleanup_error;
	filesystem::remove_all(output_meshdir, cleanup_error);
	error_code create_error;
	filesystem::create_directories(output_meshdir, create_error);
	if (create_error) {
		throw runtime_error(
			"Failed to create MuJoCo visual mesh directory: " +
			output_meshdir.string() + ": " + create_error.message());
	}
	const array<string, 10> mesh_names = {
		"link0.obj",
		"link1.obj",
		"link2.obj",
		"link3.obj",
		"link4.obj",
		"link5.obj",
		"link6.obj",
		"link7.obj",
		"hand.obj",
		"finger.obj"};

	map<string, vector<PandaVisualMeshPart>> visual_mesh_parts;
	for (const auto& mesh_name : mesh_names) {
		const filesystem::path source_obj = source_mesh_root / mesh_name;
		visual_mesh_parts[mesh_name] = writeSanitizedObj(source_obj, output_meshdir);

		const filesystem::path source_mtl =
			source_obj.parent_path() / (source_obj.stem().string() + ".mtl");
		if (filesystem::exists(source_mtl)) {
			filesystem::copy_file(
				source_mtl,
				output_meshdir / source_mtl.filename(),
				filesystem::copy_options::overwrite_existing);
		}
	}
	return visual_mesh_parts;
}

//------------------------------------------------------------------------------
vector<PandaVisualMeshPart> writeSanitizedObj(const filesystem::path& source_obj,
											  const filesystem::path& output_meshdir) {
	ifstream input(source_obj);
	if (!input) {
		throw runtime_error("Failed to open Panda visual mesh: " + source_obj.string());
	}

	const auto material_colors =
		readMtlMaterialColors(source_obj.parent_path() / (source_obj.stem().string() + ".mtl"));
	vector<string> geometry_lines;
	map<string, vector<string>> faces_by_material;
	string current_material = "default";
	string line;
	while (getline(input, line)) {
		if (line.rfind("v ", 0) == 0 || line.rfind("vt ", 0) == 0) {
			geometry_lines.push_back(line);
			continue;
		}

		if (line.rfind("usemtl ", 0) == 0) {
			istringstream stream(line);
			string command;
			stream >> command >> current_material;
			if (current_material.empty()) {
				current_material = "default";
			}
			continue;
		}

		if (line.rfind("f ", 0) != 0) {
			continue;
		}

		istringstream stream(line);
		string token;
		stream >> token;
		ostringstream face;
		face << "f";
		while (stream >> token) {
			face << " " << stripObjNormalIndex(token);
		}
		faces_by_material[current_material].push_back(face.str());
	}

	vector<PandaVisualMeshPart> parts;
	int part_index = 0;
	const string stem = source_obj.stem().string();
	for (const auto& [material_name, faces] : faces_by_material) {
		if (faces.empty()) {
			continue;
		}

		const string material_id = sanitizedIdentifier(material_name);
		const string part_filename =
			stem + "__" + to_string(part_index) + "__" + material_id + ".obj";
		const filesystem::path output_obj = output_meshdir / part_filename;
		ofstream output(output_obj);
		if (!output) {
			throw runtime_error("Failed to create MuJoCo visual mesh: " + output_obj.string());
		}

		output << "# Material-split for MuJoCo from " << source_obj.filename().string()
			   << ", material " << material_name << "\n";
		for (const string& geometry_line : geometry_lines) {
			output << geometry_line << "\n";
		}
		for (const string& face : faces) {
			output << face << "\n";
		}

		PandaVisualMeshPart part;
		part.filename = part_filename;
		part.material_name =
			"panda_" + stem + "_" + to_string(part_index) + "_" + material_id;
		const auto color = material_colors.find(material_name);
		if (color != material_colors.end()) {
			part.rgba = color->second;
		}
		parts.push_back(part);
		++part_index;
	}
	return parts;
}

//------------------------------------------------------------------------------
map<string, array<double, 4>> readMtlMaterialColors(const filesystem::path& mtl_file) {
	map<string, array<double, 4>> material_colors;
	ifstream input(mtl_file);
	if (!input) {
		return material_colors;
	}

	string current_material;
	string line;
	while (getline(input, line)) {
		istringstream stream(line);
		string command;
		stream >> command;
		if (command == "newmtl") {
			stream >> current_material;
			if (!current_material.empty()) {
				material_colors[current_material] = {0.8, 0.8, 0.8, 1.0};
			}
			continue;
		}

		if (current_material.empty()) {
			continue;
		}

		if (command == "Kd") {
			double r = 0.8;
			double g = 0.8;
			double b = 0.8;
			stream >> r >> g >> b;
			auto& rgba = material_colors[current_material];
			rgba[0] = std::clamp(r, 0.0, 1.0);
			rgba[1] = std::clamp(g, 0.0, 1.0);
			rgba[2] = std::clamp(b, 0.0, 1.0);
		} else if (command == "d") {
			double alpha = 1.0;
			stream >> alpha;
			material_colors[current_material][3] = std::clamp(alpha, 0.0, 1.0);
		} else if (command == "Tr") {
			double transparency = 0.0;
			stream >> transparency;
			material_colors[current_material][3] =
				std::clamp(1.0 - transparency, 0.0, 1.0);
		}
	}
	return material_colors;
}

//------------------------------------------------------------------------------
void replacePandaVisualBlocks(
	string& xml,
	const map<string, vector<PandaVisualMeshPart>>& visual_mesh_parts) {
	const string open_tag = "<visual>";
	const string close_tag = "</visual>";
	size_t visual_start = xml.find(open_tag);
	while (visual_start != string::npos) {
		const size_t visual_end = xml.find(close_tag, visual_start);
		if (visual_end == string::npos) {
			return;
		}

		const size_t block_end = visual_end + close_tag.size();
		const string visual_block = xml.substr(visual_start, block_end - visual_start);
		const string filename_marker = "filename=\"";
		size_t filename_start = visual_block.find(filename_marker);
		if (filename_start == string::npos) {
			visual_start = xml.find(open_tag, block_end);
			continue;
		}
		filename_start += filename_marker.size();
		const size_t filename_end = visual_block.find('"', filename_start);
		if (filename_end == string::npos) {
			visual_start = xml.find(open_tag, block_end);
			continue;
		}

		const string mesh_filename =
			visual_block.substr(filename_start, filename_end - filename_start);
		const string mesh_key = filesystem::path(mesh_filename).filename().string();
		const auto mesh_parts = visual_mesh_parts.find(mesh_key);
		if (mesh_parts == visual_mesh_parts.end() || mesh_parts->second.empty()) {
			visual_start = xml.find(open_tag, block_end);
			continue;
		}

		string replacement;
		for (const auto& mesh_part : mesh_parts->second) {
			replacement += buildPandaVisualBlock(visual_block, mesh_part);
		}
		xml.replace(visual_start, block_end - visual_start, replacement);
		visual_start = xml.find(open_tag, visual_start + replacement.size());
	}
}

//------------------------------------------------------------------------------
string buildPandaVisualBlock(
	const string& original_block,
	const PandaVisualMeshPart& mesh_part) {
	string origin_block;
	const size_t origin_start = original_block.find("<origin");
	if (origin_start != string::npos) {
		const size_t origin_end = original_block.find("/>", origin_start);
		if (origin_end != string::npos) {
			origin_block = original_block.substr(origin_start, origin_end + 2 - origin_start);
		}
	}

	ostringstream visual;
	visual << "\t\t<visual>\n";
	if (!origin_block.empty()) {
		visual << "\t\t\t" << origin_block << "\n";
	}
	visual << "\t\t\t<geometry>\n";
	visual << "\t\t\t\t<mesh filename=\"" << xmlAttributeEscape(mesh_part.filename) << "\"/>\n";
	visual << "\t\t\t</geometry>\n";
	visual << "\t\t\t<material name=\"" << xmlAttributeEscape(mesh_part.material_name) << "\">\n";
	visual << fixed << setprecision(6);
	visual << "\t\t\t\t<color rgba=\""
		   << mesh_part.rgba[0] << " "
		   << mesh_part.rgba[1] << " "
		   << mesh_part.rgba[2] << " "
		   << mesh_part.rgba[3] << "\" />\n";
	visual << "\t\t\t</material>\n";
	visual << "\t\t</visual>\n";
	return visual.str();
}

//------------------------------------------------------------------------------
string stripObjNormalIndex(const string& token) {
	const size_t first_slash = token.find('/');
	if (first_slash == string::npos) {
		return token;
	}

	const size_t second_slash = token.find('/', first_slash + 1);
	if (second_slash == string::npos) {
		return token;
	}

	if (second_slash == first_slash + 1) {
		return token.substr(0, first_slash);
	}
	return token.substr(0, second_slash);
}

//------------------------------------------------------------------------------
string sanitizedIdentifier(const string& text) {
	string sanitized;
	sanitized.reserve(text.size());
	for (const char ch : text) {
		const bool is_alnum =
			(ch >= 'a' && ch <= 'z') ||
			(ch >= 'A' && ch <= 'Z') ||
			(ch >= '0' && ch <= '9');
		sanitized += is_alnum ? ch : '_';
	}
	if (sanitized.empty()) {
		return "default";
	}
	return sanitized;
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
void removeXmlBlocks(string& text, const string& tag_name) {
	const string open_tag = "<" + tag_name;
	const string close_tag = "</" + tag_name + ">";
	size_t start = text.find(open_tag);
	while (start != string::npos) {
		const size_t end = text.find(close_tag, start);
		if (end == string::npos) {
			return;
		}
		text.erase(start, end + close_tag.size() - start);
		start = text.find(open_tag, start);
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
void addGoalPreviewFrames() {
	if (!g_show_task_frames.load()) {
		return;
	}

	Vector3d current_position;
	Matrix3d current_orientation;
	Matrix3d goal_orientation;
	vector<Vector3d> goal_positions;
	bool frames_valid = false;
	{
		lock_guard<mutex> lock(mutex_robot);
		current_position = display_ee_position;
		current_orientation = display_ee_orientation;
		goal_orientation = display_preview_control_orientation;
		goal_positions = display_preview_goal_positions;
		frames_valid = display_task_frames_valid;
	}

	if (!frames_valid) {
		return;
	}

	addCoordinateFrame(current_position, current_orientation, 0.36, 0.010, 1.0);
	if (!g_show_goal_preview.load()) {
		return;
	}

	for (const Vector3d& goal_position : goal_positions) {
		addCoordinateFrame(goal_position, goal_orientation, 0.30, 0.0065, 0.68);
	}
}

//------------------------------------------------------------------------------
void addGhostConfigurations() {
	if (!g_show_goal_preview.load() || !g_mujoco_model ||
		g_preview_ghost_rgba.empty()) {
		return;
	}

	for (size_t i = 0; i < g_preview_ghost_data.size(); ++i) {
		mjData* ghost_data = g_preview_ghost_data[i];
		if (!ghost_data) {
			continue;
		}

		const int first_geom = g_scene.ngeom;
		mjv_addGeoms(
			g_mujoco_model,
			ghost_data,
			&g_option,
			nullptr,
			mjCAT_DYNAMIC,
			&g_scene);
		const array<float, 4>& rgba =
			g_preview_ghost_rgba[i % g_preview_ghost_rgba.size()];
		for (int geom_id = first_geom; geom_id < g_scene.ngeom; ++geom_id) {
			mjvGeom& geom = g_scene.geoms[geom_id];
			geom.rgba[0] = 0.35f * geom.rgba[0] + 0.65f * rgba[0];
			geom.rgba[1] = 0.35f * geom.rgba[1] + 0.65f * rgba[1];
			geom.rgba[2] = 0.35f * geom.rgba[2] + 0.65f * rgba[2];
			geom.rgba[3] = rgba[3];
			geom.emission = std::max(geom.emission, 0.08f);
			geom.specular *= 0.20f;
			geom.shininess *= 0.50f;
			geom.reflectance = 0.0f;
		}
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
	constexpr double arc_start = 0.5 * (pi - arc_length);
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
vector<DisplayJointAxis> collectPandaJointAxes(const mjData* data) {
	vector<DisplayJointAxis> axes;
	if (!g_mujoco_model || !data) {
		return axes;
	}

	int arm_joint_index = 0;
	for (int joint_id = 0; joint_id < g_mujoco_model->njnt; ++joint_id) {
		if (g_mujoco_model->jnt_type[joint_id] != mjJNT_HINGE) {
			continue;
		}

		const char* joint_name =
			mj_id2name(g_mujoco_model, mjOBJ_JOINT, joint_id);
		if (!joint_name || string(joint_name).rfind("joint", 0) != 0) {
			continue;
		}

		const mjtNum* anchor = data->xanchor + 3 * joint_id;
		const mjtNum* axis = data->xaxis + 3 * joint_id;
		Vector3d direction(axis[0], axis[1], axis[2]);
		if (direction.norm() <= 1e-6) {
			continue;
		}

		DisplayJointAxis display_axis;
		display_axis.joint_id = joint_id;
		display_axis.arm_joint_index = arm_joint_index++;
		display_axis.center = Vector3d(anchor[0], anchor[1], anchor[2]);
		display_axis.direction = direction.normalized();
		axes.push_back(display_axis);
	}

	return axes;
}

//------------------------------------------------------------------------------
void applyCoincidentAxisOffsets(
	vector<DisplayJointAxis>& axes,
	const double offset_step) {
	vector<bool> grouped(axes.size(), false);
	for (size_t axis_index = 0; axis_index < axes.size(); ++axis_index) {
		if (grouped[axis_index]) {
			continue;
		}

		vector<size_t> group_indices = {axis_index};
		grouped[axis_index] = true;
		for (size_t candidate_index = axis_index + 1;
			 candidate_index < axes.size();
			 ++candidate_index) {
			if (grouped[candidate_index]) {
				continue;
			}

			if (areCoincidentAxes(axes[axis_index], axes[candidate_index])) {
				group_indices.push_back(candidate_index);
				grouped[candidate_index] = true;
			}
		}

		if (group_indices.size() < 2) {
			continue;
		}

		const Vector3d offset_direction =
			jointAxisOffsetDirection(axes[axis_index].direction);
		const double center_index = 0.5 * static_cast<double>(group_indices.size() - 1);
		for (size_t group_index = 0; group_index < group_indices.size(); ++group_index) {
			const double offset_count = static_cast<double>(group_index) - center_index;
			axes[group_indices[group_index]].visual_offset =
				offset_count * offset_step * offset_direction;
		}
	}
}

//------------------------------------------------------------------------------
bool areCoincidentAxes(
	const DisplayJointAxis& first,
	const DisplayJointAxis& second) {
	constexpr double direction_alignment_threshold = 0.995;
	constexpr double axis_distance_threshold = 0.025;

	const double direction_alignment =
		std::abs(first.direction.dot(second.direction));
	if (direction_alignment < direction_alignment_threshold) {
		return false;
	}

	const Vector3d center_delta = second.center - first.center;
	const Vector3d perpendicular_delta =
		center_delta - center_delta.dot(first.direction) * first.direction;
	return perpendicular_delta.norm() < axis_distance_threshold;
}

//------------------------------------------------------------------------------
Vector3d jointAxisOffsetDirection(const Vector3d& axis_direction) {
	Vector3d reference = Vector3d::UnitZ();
	if (std::abs(axis_direction.dot(reference)) > 0.9) {
		reference = Vector3d::UnitX();
	}

	Vector3d offset_direction = axis_direction.cross(reference);
	if (offset_direction.norm() <= 1e-6) {
		offset_direction = Vector3d::UnitY();
	}
	return offset_direction.normalized();
}

//------------------------------------------------------------------------------
void addDashedJointAxes(const mjData* data) {
	if (!g_show_joint_axes.load()) {
		return;
	}
	if (!g_mujoco_model || !data) {
		return;
	}

	constexpr double axis_half_length = 0.42;
	constexpr double dash_length = 0.055;
	constexpr double gap_length = 0.045;
	constexpr double axis_width = 0.0045;
	const float axis_rgba[4] = {0.10f, 0.35f, 1.0f, 0.72f};

	vector<DisplayJointAxis> axes = collectPandaJointAxes(data);
	applyCoincidentAxisOffsets(axes, 0.030);

	for (const DisplayJointAxis& axis : axes) {
		for (double offset = -axis_half_length + 0.5 * dash_length;
			 offset <= axis_half_length - 0.5 * dash_length + 1e-9;
			 offset += dash_length + gap_length) {
			addDirectionCylinder(
				axis.center + axis.visual_offset + offset * axis.direction,
				axis.direction,
				dash_length,
				axis_width,
				axis_rgba);
		}
	}
}

//------------------------------------------------------------------------------
void addRightSingularVectorJointAxes(const mjData* data) {
	if (!g_show_right_singular_vector_axes.load()) {
		return;
	}
	if (!g_mujoco_model || !data) {
		return;
	}

	vector<VectorXd> right_singular_vectors;
	{
		lock_guard<mutex> lock(mutex_robot);
		right_singular_vectors = display_right_singular_vectors;
	}
	if (right_singular_vectors.empty()) {
		return;
	}

	constexpr double min_axis_half_length = 0.14;
	constexpr double axis_half_length_range = 0.34;
	constexpr double dash_length = 0.065;
	constexpr double gap_length = 0.040;
	constexpr double axis_width = 0.0075;
	const float positive_rgba[4] = {1.0f, 0.78f, 0.08f, 0.88f};
	const float negative_rgba[4] = {0.72f, 0.18f, 1.0f, 0.88f};

	vector<DisplayJointAxis> axes = collectPandaJointAxes(data);
	applyCoincidentAxisOffsets(axes, 0.040);
	if (axes.empty()) {
		return;
	}

	for (const VectorXd& right_singular_vector : right_singular_vectors) {
		if (right_singular_vector.size() == 0) {
			continue;
		}
		const double max_abs_component = right_singular_vector.cwiseAbs().maxCoeff();
		if (max_abs_component <= 1e-6) {
			continue;
		}

		for (const DisplayJointAxis& axis : axes) {
			if (axis.arm_joint_index >= right_singular_vector.size()) {
				continue;
			}

			const double component = right_singular_vector(axis.arm_joint_index);
			const double component_scale = std::abs(component) / max_abs_component;
			if (component_scale <= 1e-3) {
				continue;
			}

			const double axis_half_length =
				min_axis_half_length + axis_half_length_range * component_scale;
			const float* rgba = component >= 0.0 ? positive_rgba : negative_rgba;
			for (double offset = -axis_half_length + 0.5 * dash_length;
				 offset <= axis_half_length - 0.5 * dash_length + 1e-9;
				 offset += dash_length + gap_length) {
				addDirectionCylinder(
					axis.center + axis.visual_offset + offset * axis.direction,
					axis.direction,
					dash_length,
					axis_width,
					rgba);
			}
		}
	}
}

//------------------------------------------------------------------------------
void addSingularityDirections() {
	if (!g_show_singularity_directions.load()) {
		return;
	}

	Vector3d start;
	vector<DisplaySingularityDirection> directions;
	{
		lock_guard<mutex> lock(mutex_robot);
		start = display_singularity_position;
		directions = display_singularity_directions;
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
void updateSingularityDirections(
	const Vector3d& start,
	const vector<SaiPrimitives::Singularity>& singularities,
	const bool print_summary) {
	vector<DisplaySingularityDirection> directions;
	vector<VectorXd> right_singular_vectors;
	int type_1_linear_count = 0;
	int type_1_angular_count = 0;
	int type_2_linear_count = 0;
	int type_2_angular_count = 0;

	const auto add_direction =
		[&directions](
			const Vector3d& direction,
			const array<float, 4>& rgba,
			const double length,
			const double width,
			const bool draw_linear_arrowheads,
			const bool draw_angular_circular_arrow) {
			if (direction.norm() <= 1e-6) {
				return false;
			}
			DisplaySingularityDirection display_direction;
			display_direction.direction = direction;
			display_direction.rgba = rgba;
			display_direction.length = length;
			display_direction.width = width;
			display_direction.draw_linear_arrowheads = draw_linear_arrowheads;
			display_direction.draw_angular_circular_arrow = draw_angular_circular_arrow;
			directions.push_back(display_direction);
			return true;
		};

	for (const auto& singularity : singularities) {
		if (singularity.v.size() > 0) {
			right_singular_vectors.push_back(singularity.v);
		}

		if (singularity.type == SaiPrimitives::TYPE_1_SINGULARITY &&
			singularity.u.size() >= 3) {
			if (add_direction(
					singularity.u.head<3>(),
					{1.0f, 0.04f, 0.02f, 1.0f},
					0.65,
					0.010,
					true,
					false)) {
				++type_1_linear_count;
			}
			if (singularity.u.size() >= 6 &&
				add_direction(
					singularity.u.tail<3>(),
					{0.04f, 0.88f, 0.18f, 1.0f},
					0.58,
					0.009,
					false,
					true)) {
				++type_1_angular_count;
			}
		} else if (singularity.type == SaiPrimitives::TYPE_2_SINGULARITY) {
			if (singularity.u.size() >= 3 &&
				add_direction(
					singularity.u.head<3>(),
					{1.0f, 0.04f, 0.02f, 1.0f},
					0.65,
					0.010,
					true,
					false)) {
				++type_2_linear_count;
			}
			if (singularity.u.size() >= 6 &&
				add_direction(
					singularity.u.tail<3>(),
					{0.04f, 0.88f, 0.18f, 1.0f},
					0.58,
					0.009,
					false,
					true)) {
				++type_2_angular_count;
			}
		}
	}

	{
		lock_guard<mutex> lock(mutex_robot);
		display_singularity_position = start;
		display_singularity_directions = directions;
		display_right_singular_vectors = right_singular_vectors;
	}

	if (!print_summary) {
		return;
	}

	cout << "Singular directions after one controller cycle: "
		 << "active singularities=" << singularities.size()
		 << ", rendered cylinders=" << directions.size()
		 << ", type 1 linear rendered=" << type_1_linear_count
		 << ", type 1 angular rendered=" << type_1_angular_count
		 << ", type 2 linear rendered=" << type_2_linear_count
		 << ", type 2 angular rendered=" << type_2_angular_count
		 << ", right singular vectors=" << right_singular_vectors.size()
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
		cout << "    u: " << singularity.u.transpose() << endl;
		cout << "    v: " << singularity.v.transpose() << endl;
		if (singularity.u.size() >= 3) {
			const Vector3d linear = singularity.u.head<3>();
			cout << "    linear head<3>: " << linear.transpose();
			if (linear.norm() > 1e-6) {
				cout << " | normalized: " << linear.normalized().transpose();
			}
			cout << endl;
		}
		if (singularity.u.size() >= 6) {
			const Vector3d angular = singularity.u.tail<3>();
			cout << "    angular tail<3>: " << angular.transpose();
			if (angular.norm() > 1e-6) {
				cout << " | normalized: " << angular.normalized().transpose();
			}
			cout << endl;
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
	const Affine3d compliant_frame = pandaType1CompliantFrame();

	auto motion_force_task = make_unique<SaiPrimitives::MotionForceTask>(
		robot, link_name, compliant_frame);
	configurePandaType1MotionTask(*motion_force_task);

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
		cout << "  v: " << singularity.v.transpose() << endl;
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
	addGrayBackdrop();
	addCheckerboardFloor();
	addGhostConfigurations();
	addGoalPreviewFrames();
	addDashedJointAxes(data);
	addRightSingularVectorJointAxes(data);
	addSingularityDirections();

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
