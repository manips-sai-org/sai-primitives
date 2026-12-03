/*
 * Friday bimanual pose control through MultiTaskHandler.
 *
 * The example uses the planar fixed-wheels Friday model, coordinates the left
 * and right wrist pose tasks at equal priority, and applies a light upper-body
 * posture task in the alpha-aware stacked-task nullspace.
 */

#include <math.h>
#include <signal.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "MultiTaskHandler.h"
#include "SaiGraphics.h"
#include "SaiModel.h"
#include "SaiSimulation.h"
#include "tasks/JointTask.h"
#include "tasks/MotionForceTask.h"
#include "timer/LoopTimer.h"

using namespace Eigen;
using namespace std;

namespace {

const string world_file = "${EXAMPLE_28_FOLDER}/world.urdf";
const string robot_file =
	"${SAI_MODEL_URDF_FOLDER}/friday/FM26A_fixed_wheels_planar.urdf";
const string robot_name = "FRIDAY";

constexpr double kLoopFrequency = 1000.0;
constexpr double kTimeStep = 1.0 / kLoopFrequency;
constexpr int kRenderStride = 16;
constexpr int kGuiDiagnosticsStride = 1000;
constexpr int kHeadlessDiagnosticsStride = 250;

constexpr double kReachStartTime = 1.0;
constexpr double kReachDuration = 8.0;
const Vector3d kForwardReach(0.18, 0.0, 0.0);

constexpr double kPoseKp = 100.0;
constexpr double kPoseKv = 20.0;
constexpr double kPostureKp = 8.0;
constexpr double kPostureKv = 5.0;

atomic_bool fSimulationRunning{false};

void sighandler(int) { fSimulationRunning = false; }

double parseHeadlessDuration(int argc, char** argv) {
	for (int i = 1; i < argc; ++i) {
		if (string(argv[i]) == "--headless-debug") {
			if (i + 1 < argc) {
				return stod(argv[i + 1]);
			}
			return 12.0;
		}
	}
	return 0.0;
}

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

string createSimulationWorldWithCollisionsDisabled() {
	const string source_urdf = SaiModel::ReplaceUrdfPathPrefix(robot_file);
	ifstream input(source_urdf);
	if (!input) {
		throw runtime_error("Could not open Friday URDF: " + source_urdf);
	}

	string xml{istreambuf_iterator<char>(input), istreambuf_iterator<char>()};
	removeXmlBlocks(xml, "collision");
	if (xml.find("<collision") != string::npos) {
		throw runtime_error("Could not disable all Friday collision blocks");
	}

	const filesystem::path output_dir =
		filesystem::temp_directory_path() / "sai_primitives_friday_multitask";
	filesystem::create_directories(output_dir);

	const filesystem::path sim_urdf =
		output_dir / "FM26A_fixed_wheels_planar_no_collision.urdf";
	ofstream urdf_output(sim_urdf);
	if (!urdf_output) {
		throw runtime_error("Could not write Friday simulation URDF: " +
							sim_urdf.string());
	}
	urdf_output << xml;

	const filesystem::path sim_world = output_dir / "world.urdf";
	ofstream world_output(sim_world);
	if (!world_output) {
		throw runtime_error("Could not write Friday simulation world: " +
							sim_world.string());
	}
	world_output << "<?xml version=\"1.0\" ?>\n\n";
	world_output << "<world name=\"friday_multitask_sim_world\" gravity=\"0.0 0.0 0.0\">\n";
	world_output << "\t<robot name=\"" << robot_name << "\">\n";
	world_output << "\t\t<model dir=\"" << output_dir.string() << "\" path=\""
				 << sim_urdf.filename().string() << "\" name=\"FM26A\" />\n";
	world_output << "\t\t<origin xyz=\"0.0 0.0 0.0\" rpy=\"0 0 0\" />\n";
	world_output << "\t</robot>\n";
	world_output << "</world>\n";

	cout << "Simulation collisions disabled: " << sim_world.string() << endl;
	return sim_world.string();
}

bool startsWith(const string& text, const string& prefix) {
	return text.rfind(prefix, 0) == 0;
}

bool isControlledUpperBodyJoint(const string& joint_name) {
	return startsWith(joint_name, "waist_") ||
		   startsWith(joint_name, "right_arm_") ||
		   startsWith(joint_name, "left_arm_");
}

vector<int> controlledUpperBodyJointIndices(
	const shared_ptr<SaiModel::SaiModel>& robot) {
	vector<int> indices;
	for (int i = 0; i < robot->dof(); ++i) {
		if (isControlledUpperBodyJoint(robot->jointName(i))) {
			indices.push_back(i);
		}
	}
	if (indices.empty()) {
		throw runtime_error("No Friday upper-body joints were found");
	}
	return indices;
}

MatrixXd selectionMatrixFromIndices(const vector<int>& indices,
									const int dof) {
	MatrixXd selection = MatrixXd::Zero(indices.size(), dof);
	for (int row = 0; row < static_cast<int>(indices.size()); ++row) {
		selection(row, indices[row]) = 1.0;
	}
	return selection;
}

MatrixXd projectionMatrixFromIndices(const vector<int>& indices,
									 const int dof) {
	MatrixXd projection = MatrixXd::Zero(dof, dof);
	for (const int index : indices) {
		projection(index, index) = 1.0;
	}
	return projection;
}

VectorXd effortLimitVector(const shared_ptr<SaiModel::SaiModel>& robot) {
	const auto limits = robot->jointLimits();
	VectorXd effort_limits = VectorXd::Constant(robot->dof(), 50.0);
	for (int i = 0; i < robot->dof(); ++i) {
		const double effort = abs(limits[i].effort);
		if (isfinite(effort) && effort > 0.0) {
			effort_limits(i) = effort;
		}
	}
	return effort_limits;
}

VectorXd clampTorques(const VectorXd& torques,
					  const VectorXd& effort_limits) {
	if (torques.size() != effort_limits.size()) {
		throw runtime_error("Torque vector and effort limits size mismatch");
	}
	return torques.cwiseMin(effort_limits).cwiseMax(-effort_limits);
}

bool isFiniteVector(const VectorXd& vector) {
	return vector.array().isFinite().all();
}

void updateRobotFromSimulation(shared_ptr<SaiModel::SaiModel> robot,
							   shared_ptr<SaiSimulation::SaiSimulation> sim) {
	robot->setQ(sim->getJointPositions(robot_name));
	robot->setDq(sim->getJointVelocities(robot_name));
	robot->updateModel(true);
}

double smoothStep(const double time) {
	const double u = clamp(
		(time - kReachStartTime) / kReachDuration, 0.0, 1.0);
	return u * u * (3.0 - 2.0 * u);
}

double smoothStepVelocity(const double time) {
	const double u = clamp(
		(time - kReachStartTime) / kReachDuration, 0.0, 1.0);
	if (u <= 0.0 || u >= 1.0) {
		return 0.0;
	}
	return 6.0 * u * (1.0 - u) / kReachDuration;
}

double smoothStepAcceleration(const double time) {
	const double u = clamp(
		(time - kReachStartTime) / kReachDuration, 0.0, 1.0);
	if (u <= 0.0 || u >= 1.0) {
		return 0.0;
	}
	return 6.0 * (1.0 - 2.0 * u) / (kReachDuration * kReachDuration);
}

class FridayBimanualController {
public:
	explicit FridayBimanualController(shared_ptr<SaiModel::SaiModel> robot)
		: _robot(robot),
		  _right_task(make_shared<SaiPrimitives::MotionForceTask>(
			  robot, "right_arm_7", Affine3d::Identity(), "right_wrist_pose")),
		  _left_task(make_shared<SaiPrimitives::MotionForceTask>(
			  robot, "left_arm_7", Affine3d::Identity(), "left_wrist_pose")) {
		const int dof = _robot->dof();
		_controlled_joint_indices = controlledUpperBodyJointIndices(_robot);
		_controlled_joint_selection =
			selectionMatrixFromIndices(_controlled_joint_indices, dof);
		_controlled_joint_projection =
			projectionMatrixFromIndices(_controlled_joint_indices, dof);
		_torque_limits = effortLimitVector(_robot);

		configurePoseTask(_right_task);
		configurePoseTask(_left_task);

		_tasks = {_right_task, _left_task};
		_multi_task_handler =
			make_unique<SaiPrimitives::MultiTaskHandler>(_robot, _tasks);
		_multi_task_handler->setTaskProjection(_controlled_joint_projection);
		_multi_task_handler->setRetentionThresholds(0.05, 0.25);
		_multi_task_handler->setOrthogonalityTolerance(1e-7);

		_posture_task = make_shared<SaiPrimitives::JointTask>(
			_robot, _controlled_joint_selection,
			"upper_body_posture_in_stacked_nullspace");
		_posture_task->setDynamicDecouplingType(
			SaiPrimitives::BOUNDED_CONDITION_NUMBER);
		_posture_task->disableInternalOtg();
		_posture_task->disableVelocitySaturation();
		_posture_task->setGains(kPostureKp, kPostureKv);
		_posture_task->setGoalPosition(
			_controlled_joint_selection * _robot->q());

		_right_start_position =
			_robot->positionInWorld("right_arm_7", Vector3d::Zero());
		_left_start_position =
			_robot->positionInWorld("left_arm_7", Vector3d::Zero());
		_right_start_orientation = _robot->rotationInWorld("right_arm_7");
		_left_start_orientation = _robot->rotationInWorld("left_arm_7");

		cout << "Controlled upper-body joints: ";
		for (const int index : _controlled_joint_indices) {
			cout << _robot->jointName(index) << " ";
		}
		cout << endl;
	}

	VectorXd computeTorques(const double time) {
		_multi_task_handler->updateTaskModels();
		_posture_task->updateTaskModel(
			_multi_task_handler->getStackedTasksNullspace());

		const double s = smoothStep(time);
		const double ds = smoothStepVelocity(time);
		const double dds = smoothStepAcceleration(time);
		setPoseGoals(_right_task, _right_start_position,
					 _right_start_orientation, s, ds, dds);
		setPoseGoals(_left_task, _left_start_position,
					 _left_start_orientation, s, ds, dds);

		const vector<VectorXd> task_torques = {
			_right_task->computeTorques(), _left_task->computeTorques()};
		_last_bimanual_torques =
			_multi_task_handler->computeTorques(task_torques);
		_last_posture_torques =
			_posture_task->computeTorques(_last_bimanual_torques);
		_last_raw_torques = _last_bimanual_torques + _last_posture_torques;

		const VectorXd commanded_torques =
			_controlled_joint_projection * _last_raw_torques;
		_last_commanded_torques =
			clampTorques(commanded_torques, _torque_limits);
		return _last_commanded_torques;
	}

	void printDiagnostics(const double time) const {
		const auto& diagnostics = _multi_task_handler->getDiagnostics();
		cout << "time: " << time
			 << "  right_err: "
			 << (_right_task->getGoalPosition() -
				 _right_task->getCurrentPosition())
					.norm()
			 << "  left_err: "
			 << (_left_task->getGoalPosition() -
				 _left_task->getCurrentPosition())
					.norm()
			 << "  |tau_tasks|: " << _last_bimanual_torques.norm()
			 << "  |tau_posture|: " << _last_posture_torques.norm()
			 << "  |tau_raw|: " << _last_raw_torques.norm()
			 << "  |tau|: " << _last_commanded_torques.norm();
		if (diagnostics.eigenvalues.size() > 0) {
			cout << "  Kmin: " << diagnostics.eigenvalues.minCoeff()
				 << "  alpha_min: "
				 << diagnostics.retention_gains.minCoeff()
				 << "  orth: "
				 << diagnostics.max_orthogonality_error;
		}
		cout << endl;
	}

private:
	void configurePoseTask(
		const shared_ptr<SaiPrimitives::MotionForceTask>& task) {
		task->setDynamicDecouplingType(
			SaiPrimitives::BOUNDED_CONDITION_NUMBER);
		task->disableInternalOtg();
		task->disableVelocitySaturation();
		task->setPosControlGains(kPoseKp, kPoseKv);
		task->setOriControlGains(kPoseKp, kPoseKv);
	}

	void setPoseGoals(const shared_ptr<SaiPrimitives::MotionForceTask>& task,
					  const Vector3d& start_position,
					  const Matrix3d& start_orientation, const double s,
					  const double ds, const double dds) {
		task->setGoalPosition(start_position + s * kForwardReach);
		task->setGoalLinearVelocity(ds * kForwardReach);
		task->setGoalLinearAcceleration(dds * kForwardReach);
		task->setGoalOrientation(start_orientation);
		task->setGoalAngularVelocity(Vector3d::Zero());
		task->setGoalAngularAcceleration(Vector3d::Zero());
	}

	shared_ptr<SaiModel::SaiModel> _robot;
	shared_ptr<SaiPrimitives::MotionForceTask> _right_task;
	shared_ptr<SaiPrimitives::MotionForceTask> _left_task;
	shared_ptr<SaiPrimitives::JointTask> _posture_task;
	vector<shared_ptr<SaiPrimitives::MotionForceTask>> _tasks;
	unique_ptr<SaiPrimitives::MultiTaskHandler> _multi_task_handler;

	vector<int> _controlled_joint_indices;
	MatrixXd _controlled_joint_selection;
	MatrixXd _controlled_joint_projection;
	VectorXd _torque_limits;

	Vector3d _right_start_position;
	Vector3d _left_start_position;
	Matrix3d _right_start_orientation;
	Matrix3d _left_start_orientation;

	VectorXd _last_bimanual_torques;
	VectorXd _last_posture_torques;
	VectorXd _last_raw_torques;
	VectorXd _last_commanded_torques;
};

void runExample(shared_ptr<SaiModel::SaiModel> robot,
				shared_ptr<SaiSimulation::SaiSimulation> sim,
				shared_ptr<SaiGraphics::SaiGraphics> graphics,
				const double headless_duration) {
	const bool headless = graphics == nullptr;
	const int diagnostics_stride =
		headless ? kHeadlessDiagnosticsStride : kGuiDiagnosticsStride;
	const int max_steps =
		headless ? static_cast<int>(headless_duration / kTimeStep) : -1;

	sim->setTimestep(kTimeStep);
	sim->setJointDamping(0.5, robot_name);
	updateRobotFromSimulation(robot, sim);

	FridayBimanualController controller(robot);
	SaiCommon::LoopTimer timer(kLoopFrequency);

	for (int step = 0; fSimulationRunning; ++step) {
		if (headless && step >= max_steps) {
			break;
		}
		if (!headless) {
			timer.waitForNextLoop();
		}

		const double time = step * kTimeStep;
		updateRobotFromSimulation(robot, sim);
		if (!isFiniteVector(robot->q()) || !isFiniteVector(robot->dq()) ||
			!robot->M().array().isFinite().all()) {
			throw runtime_error("Friday model became non-finite");
		}

		const VectorXd torques = controller.computeTorques(time);
		if (!isFiniteVector(torques)) {
			throw runtime_error("Friday command torques became non-finite");
		}

		sim->setJointTorques(robot_name, torques);
		sim->integrate();

		const VectorXd q = sim->getJointPositions(robot_name);
		const VectorXd dq = sim->getJointVelocities(robot_name);
		if (!isFiniteVector(q) || !isFiniteVector(dq)) {
			throw runtime_error("Friday simulation state became non-finite");
		}

		if (step % diagnostics_stride == 0) {
			controller.printDiagnostics(time);
		}

		if (!headless && step % kRenderStride == 0) {
			if (!graphics->isWindowOpen()) {
				break;
			}
			graphics->updateRobotGraphics(robot_name, q);
			graphics->renderGraphicsWorld();
		}
	}

	if (!headless) {
		timer.stop();
		cout << "\nFriday multitask loop timer stats:\n";
		timer.printInfoPostRun();
	}
}

}  // namespace

int main(int argc, char** argv) {
	SaiModel::URDF_FOLDERS["EXAMPLE_28_FOLDER"] =
		string(EXAMPLES_FOLDER) + "/28-friday_multitask";
	cout << "Loading URDF world model file: "
		 << SaiModel::ReplaceUrdfPathPrefix(world_file) << endl;

	signal(SIGABRT, &sighandler);
	signal(SIGTERM, &sighandler);
	signal(SIGINT, &sighandler);

	const double headless_duration = parseHeadlessDuration(argc, argv);
	const bool headless = headless_duration > 0.0;

	shared_ptr<SaiGraphics::SaiGraphics> graphics;
	if (!headless) {
		graphics = make_shared<SaiGraphics::SaiGraphics>(world_file);
	}

	auto sim = make_shared<SaiSimulation::SaiSimulation>(
		createSimulationWorldWithCollisionsDisabled());
	auto robot = make_shared<SaiModel::SaiModel>(robot_file, false);
	robot->setTRobotBase(sim->getRobotBaseTransform(robot_name));
	robot->setWorldGravity(sim->getWorldGravity());

	fSimulationRunning = true;
	runExample(robot, sim, graphics, headless_duration);
	fSimulationRunning = false;

	return 0;
}
