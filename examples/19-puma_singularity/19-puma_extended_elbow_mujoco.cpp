/*
 * Static MuJoCo visualization of the PUMA at an extended-elbow singularity.
 * The orange arrow starts at the end-effector and shows the translational
 * singular direction computed from the arm Jacobian.
 */

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <Eigen/SVD>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <math.h>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include "SaiModel.h"

using namespace std;
using namespace Eigen;

const string robot_file = "${SAI_MODEL_URDF_FOLDER}/puma/puma.urdf";
const string link_name = "end-effector";

bool fRunning = true;
void sighandler(int) { fRunning = false; }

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

Vector3d g_arrow_start = Vector3d::Zero();
Vector3d g_arrow_direction = Vector3d::UnitZ();
double g_sigma_min = 0.0;
double g_condition_number = numeric_limits<double>::infinity();

void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods);
void mouseButton(GLFWwindow* window, int button, int action, int mods);
void mouseMove(GLFWwindow* window, double xpos, double ypos);
void scroll(GLFWwindow* window, double xoffset, double yoffset);
void setMujocoQposFromVector(const mjModel* model, mjData* data, const VectorXd& q);
VectorXd extendedElbowConfiguration(const SaiModel::SaiModel& robot);
void computeSingularDirection(SaiModel::SaiModel& robot, const VectorXd& q);
string createMujocoCompatibleUrdf(const string& source_urdf);
string xmlAttributeEscape(const string& text);
void replaceAll(string& text, const string& from, const string& to);
void removeEndEffectorCylinderVisual(string& xml);
void configureLighting(mjModel* model);
void configureRobotMaterials(mjModel* model);
void applyMetallicRobotMaterial();
void addGrayBackdrop();
void addCheckerboardFloor();
void addEndEffectorArrow();
void addSceneLight(
	const int type,
	const float pos[3],
	const float dir[3],
	const float ambient[3],
	const float diffuse[3],
	const float specular[3],
	const bool cast_shadow);
void renderMujocoFrame(mjData* data);

//------------------------------------------------------------------------------
int main(int argc, char** argv) {
	(void)argc;
	(void)argv;

	SaiModel::URDF_FOLDERS["EXAMPLE_19_FOLDER"] =
		string(EXAMPLES_FOLDER) + "/19-puma_singularity";

	signal(SIGABRT, &sighandler);
	signal(SIGTERM, &sighandler);
	signal(SIGINT, &sighandler);

	auto robot = make_shared<SaiModel::SaiModel>(robot_file, false);
	const VectorXd singular_q = extendedElbowConfiguration(*robot);
	computeSingularDirection(*robot, singular_q);

	cout << "Extended elbow q: " << singular_q.transpose() << endl;
	cout << "End-effector position: " << g_arrow_start.transpose() << endl;
	cout << "Singular direction: " << g_arrow_direction.transpose() << endl;
	cout << "Arm Jv sigma_min: " << g_sigma_min
		 << ", condition number: " << g_condition_number << endl;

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
	setMujocoQposFromVector(g_mujoco_model, mujoco_data, singular_q);
	mj_forward(g_mujoco_model, mujoco_data);

	if (!glfwInit()) {
		cerr << "Failed to initialize GLFW" << endl;
		mj_deleteData(mujoco_data);
		mj_deleteModel(g_mujoco_model);
		return 1;
	}

	GLFWwindow* window =
		glfwCreateWindow(1400, 900, "PUMA extended elbow singularity", nullptr, nullptr);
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

	g_camera.azimuth = 140.0;
	g_camera.elevation = -18.0;
	g_camera.distance = 2.0;
	g_camera.lookat[0] = g_arrow_start.x() * 0.45;
	g_camera.lookat[1] = g_arrow_start.y() * 0.45;
	g_camera.lookat[2] = 0.75;

	while (fRunning && !glfwWindowShouldClose(window)) {
		setMujocoQposFromVector(g_mujoco_model, mujoco_data, singular_q);
		renderMujocoFrame(mujoco_data);

		mjrRect viewport = {0, 0, 0, 0};
		glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
		mjr_render(viewport, &g_scene, &g_context);

		ostringstream overlay;
		overlay << "MuJoCo static visualization | ESC exits\n"
				<< "orange arrow: arm translational singular direction\n"
				<< fixed << setprecision(5)
				<< "sigma_min: " << g_sigma_min
				<< " | condition: " << g_condition_number;
		const string overlay_text = overlay.str();
		mjr_overlay(
			mjFONT_NORMAL,
			mjGRID_TOPLEFT,
			viewport,
			"PUMA extended elbow singularity",
			overlay_text.c_str(),
			&g_context);

		glfwSwapBuffers(window);
		glfwPollEvents();
		this_thread::sleep_for(chrono::milliseconds(1));
	}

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
void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods) {
	(void)scancode;
	(void)mods;
	if (action == GLFW_PRESS && key == GLFW_KEY_ESCAPE) {
		glfwSetWindowShouldClose(window, GLFW_TRUE);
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
	(void)width;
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
		dx / max(1, height),
		dy / max(1, height),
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
	const int n = min<int>(model->nq, q.size());
	for (int i = 0; i < n; ++i) {
		data->qpos[i] = q(i);
	}
}

//------------------------------------------------------------------------------
VectorXd extendedElbowConfiguration(const SaiModel::SaiModel& robot) {
	VectorXd q = VectorXd::Zero(robot.qSize());
	if (q.size() >= 6) {
		q(0) = 0.0;
		q(1) = 0.0;
		q(2) = M_PI / 2.0;
		q(3) = 0.0;
		q(4) = 0.0;
		q(5) = 0.0;
	}
	return q;
}

//------------------------------------------------------------------------------
void computeSingularDirection(SaiModel::SaiModel& robot, const VectorXd& q) {
	robot.setQ(q);
	robot.setDq(VectorXd::Zero(robot.dof()));
	robot.updateModel(true);

	const MatrixXd Jv = robot.JvWorldFrame(link_name, Vector3d::Zero());
	const int arm_dof = min<int>(3, Jv.cols());
	const MatrixXd arm_jv = Jv.leftCols(arm_dof);
	JacobiSVD<MatrixXd> svd(arm_jv, ComputeFullU);
	const VectorXd singular_values = svd.singularValues();

	int min_index = 0;
	if (singular_values.size() > 0) {
		min_index = singular_values.size() - 1;
		g_sigma_min = singular_values(min_index);
		const double sigma_max = singular_values(0);
		g_condition_number =
			g_sigma_min > 1e-9 ? sigma_max / g_sigma_min : numeric_limits<double>::infinity();
	}

	Vector3d direction = svd.matrixU().col(min_index);
	if (!isfinite(direction.squaredNorm()) || direction.norm() < 1e-8) {
		direction = Vector3d::UnitZ();
	}
	direction.normalize();

	const Vector3d preferred_view_direction = Vector3d(0.35, -0.45, 0.82).normalized();
	if (direction.dot(preferred_view_direction) < 0.0) {
		direction *= -1.0;
	}

	g_arrow_start = robot.position(link_name, Vector3d::Zero());
	g_arrow_direction = direction;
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
		filesystem::temp_directory_path() / "sai_primitives_19_puma_extended_elbow_mujoco.urdf";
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
void addEndEffectorArrow() {
	constexpr double arrow_length = 0.42;
	const Vector3d arrow_end = g_arrow_start + arrow_length * g_arrow_direction;

	if (g_scene.ngeom + 2 >= g_scene.maxgeom) {
		return;
	}

	const mjtNum identity[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
	const mjtNum marker_size[3] = {0.025, 0.0, 0.0};
	const mjtNum marker_pos[3] = {g_arrow_start.x(), g_arrow_start.y(), g_arrow_start.z()};
	const float marker_rgba[4] = {1.0f, 0.88f, 0.12f, 1.0f};
	mjvGeom* marker = &g_scene.geoms[g_scene.ngeom++];
	mjv_initGeom(marker, mjGEOM_SPHERE, marker_size, marker_pos, identity, marker_rgba);
	marker->objtype = mjOBJ_UNKNOWN;
	marker->objid = -1;
	marker->category = mjCAT_DECOR;
	marker->matid = -1;
	marker->segid = -1;
	marker->emission = 0.35f;
	marker->specular = 0.35f;
	marker->shininess = 0.45f;
	marker->reflectance = 0.0f;

	const mjtNum arrow_size[3] = {0.0, 0.0, 0.0};
	const mjtNum arrow_pos[3] = {0.0, 0.0, 0.0};
	const mjtNum from[3] = {g_arrow_start.x(), g_arrow_start.y(), g_arrow_start.z()};
	const mjtNum to[3] = {arrow_end.x(), arrow_end.y(), arrow_end.z()};
	const float arrow_rgba[4] = {1.0f, 0.30f, 0.04f, 1.0f};
	mjvGeom* arrow = &g_scene.geoms[g_scene.ngeom++];
	mjv_initGeom(arrow, mjGEOM_ARROW, arrow_size, arrow_pos, identity, arrow_rgba);
	mjv_connector(arrow, mjGEOM_ARROW, 0.035, from, to);
	arrow->objtype = mjOBJ_UNKNOWN;
	arrow->objid = -1;
	arrow->category = mjCAT_DECOR;
	arrow->matid = -1;
	arrow->segid = -1;
	arrow->emission = 0.25f;
	arrow->specular = 0.20f;
	arrow->shininess = 0.35f;
	arrow->reflectance = 0.0f;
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
	addEndEffectorArrow();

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
