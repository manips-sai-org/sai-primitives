/*
 * MultiTaskHandler.cpp
 */

#include "MultiTaskHandler.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace SaiPrimitives {

MultiTaskHandler::MultiTaskHandler()
	: _retention_low_threshold(DefaultParameters::retention_low_threshold),
	  _retention_high_threshold(DefaultParameters::retention_high_threshold),
	  _blend_sharpness(DefaultParameters::blend_sharpness),
	  _pseudoinverse_threshold(DefaultParameters::pseudoinverse_threshold),
	  _orthogonality_tolerance(DefaultParameters::orthogonality_tolerance),
	  _strict_orthogonality_check(
		  DefaultParameters::strict_orthogonality_check) {}

MultiTaskHandler::MultiTaskHandler(
	std::shared_ptr<SaiModel::SaiModel>& robot,
	std::vector<std::shared_ptr<MotionForceTask>>& tasks)
	: MultiTaskHandler() {
	_robot = robot;
	setTasks(tasks);
}

void MultiTaskHandler::setTasks(
	std::vector<std::shared_ptr<MotionForceTask>>& tasks) {
	if (!_robot) {
		throw std::invalid_argument(
			"MultiTaskHandler::setTasks requires a valid robot model");
	}

	std::vector<std::string> task_names;
	for (const auto& task : tasks) {
		if (!task) {
			throw std::invalid_argument(
				"MultiTaskHandler tasks cannot contain null pointers");
		}
		if (task->getConstRobotModel() != _robot) {
			throw std::invalid_argument(
				"All tasks must use the same robot model in MultiTaskHandler");
		}
		if (std::find(task_names.begin(), task_names.end(),
					  task->getTaskName()) != task_names.end()) {
			throw std::invalid_argument(
				"Tasks in MultiTaskHandler must have unique names");
		}
		task_names.push_back(task->getTaskName());
	}

	_tasks = tasks;
	_stacked_tasks_nullspace =
		Eigen::MatrixXd::Identity(_robot->dof(), _robot->dof());
	_task_projection =
		Eigen::MatrixXd::Identity(_robot->dof(), _robot->dof());
}

void MultiTaskHandler::setTaskProjection(
	const Eigen::MatrixXd& task_projection) {
	if (!_robot) {
		throw std::invalid_argument(
			"MultiTaskHandler::setTaskProjection requires a valid robot model");
	}
	if (task_projection.rows() != _robot->dof() ||
		task_projection.cols() != _robot->dof()) {
		throw std::invalid_argument(
			"MultiTaskHandler task projection size is inconsistent with "
			"robot dof");
	}
	_task_projection = task_projection;
}

void MultiTaskHandler::setRetentionThresholds(
	const double low_threshold, const double high_threshold) {
	if (low_threshold < 0.0 || high_threshold <= low_threshold) {
		throw std::invalid_argument(
			"MultiTaskHandler retention thresholds must satisfy 0 <= low < "
			"high");
	}
	_retention_low_threshold = low_threshold;
	_retention_high_threshold = high_threshold;
}

void MultiTaskHandler::setBlendSharpness(const double blend_sharpness) {
	if (blend_sharpness < 1.0 || !std::isfinite(blend_sharpness)) {
		throw std::invalid_argument(
			"MultiTaskHandler blend sharpness must be finite and >= 1");
	}
	_blend_sharpness = blend_sharpness;
}

void MultiTaskHandler::setPseudoinverseThreshold(const double threshold) {
	if (threshold < 0.0 || !std::isfinite(threshold)) {
		throw std::invalid_argument(
			"MultiTaskHandler pseudoinverse threshold must be finite and "
			"non-negative");
	}
	_pseudoinverse_threshold = threshold;
}

void MultiTaskHandler::setOrthogonalityTolerance(const double tolerance) {
	if (tolerance < 0.0 || !std::isfinite(tolerance)) {
		throw std::invalid_argument(
			"MultiTaskHandler orthogonality tolerance must be finite and "
			"non-negative");
	}
	_orthogonality_tolerance = tolerance;
}

void MultiTaskHandler::validateRobotAndTasks() const {
	if (!_robot) {
		throw std::invalid_argument(
			"MultiTaskHandler requires a valid robot model for this method");
	}
	if (_tasks.empty()) {
		throw std::invalid_argument(
			"MultiTaskHandler requires at least one MotionForceTask");
	}
	for (const auto& task : _tasks) {
		if (!task || task->getConstRobotModel() != _robot) {
			throw std::invalid_argument(
				"Invalid MotionForceTask list in MultiTaskHandler");
		}
	}
}

const Eigen::MatrixXd& MultiTaskHandler::taskModelMassInverse() const {
	validateRobotAndTasks();

	bool use_bounded_condition_number = true;
	for (const auto& task : _tasks) {
		if (task->getDynamicDecouplingType() != BOUNDED_CONDITION_NUMBER) {
			use_bounded_condition_number = false;
			break;
		}
	}

	if (use_bounded_condition_number) {
		return _robot->MRegInv();
	}
	return _robot->MInv();
}

void MultiTaskHandler::updateTaskModels() {
	validateRobotAndTasks();

	const int dof = _robot->dof();
	const Eigen::MatrixXd N_prec =
		_task_projection.size() == 0
			? Eigen::MatrixXd::Identity(dof, dof)
			: _task_projection;
	for (auto& task : _tasks) {
		task->updateTaskModel(N_prec);
	}

	updateStackedTasksNullspace();
}

void MultiTaskHandler::updateStackedTasksNullspace() {
	validateRobotAndTasks();

	const int dof = _robot->dof();
	const Eigen::MatrixXd& M_inv = taskModelMassInverse();
	std::vector<Eigen::MatrixXd> augmented_jacobians;
	augmented_jacobians.reserve(_tasks.size());

	int total_rows = 0;
	for (const auto& task : _tasks) {
		TaskInput task_input =
			buildTaskInput(*task, Eigen::VectorXd::Zero(dof));
		Eigen::MatrixXd J_star_i =
			buildAugmentedJacobian(task_input, M_inv, false);
		total_rows += J_star_i.rows();
		augmented_jacobians.push_back(J_star_i);
	}

	if (total_rows == 0) {
		_stacked_tasks_nullspace =
			Eigen::MatrixXd::Identity(dof, dof);
		return;
	}

	Eigen::MatrixXd J_stack = Eigen::MatrixXd::Zero(total_rows, dof);
	Eigen::MatrixXd D_inv_sqrt =
		Eigen::MatrixXd::Zero(total_rows, total_rows);
	int offset = 0;
	for (const auto& J_star_i : augmented_jacobians) {
		const int rows = J_star_i.rows();
		if (rows == 0) {
			continue;
		}
		J_stack.block(offset, 0, rows, dof) = J_star_i;
		const Eigen::MatrixXd D_i =
			symmetrize(J_star_i * M_inv * J_star_i.transpose());
		D_inv_sqrt.block(offset, offset, rows, rows) =
			symmetricMatrixPower(D_i, -0.5);
		offset += rows;
	}

	const Eigen::MatrixXd H =
		symmetrize(J_stack * M_inv * J_stack.transpose());
	const Eigen::MatrixXd K =
		symmetrize(D_inv_sqrt * H * D_inv_sqrt);
	Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig_solver(K);
	if (eig_solver.info() != Eigen::Success) {
		throw std::runtime_error(
			"Eigen decomposition failed while updating MultiTaskHandler "
			"stacked nullspace");
	}

	const Eigen::VectorXd eigenvalues = eig_solver.eigenvalues();
	const Eigen::VectorXd alpha = computeRetentionGains(eigenvalues);
	_stacked_tasks_nullspace =
		alphaAwareDynamicallyConsistentNullspace(
			J_stack, D_inv_sqrt, eig_solver.eigenvectors(), eigenvalues,
			alpha, M_inv);
}

Eigen::VectorXd MultiTaskHandler::computeTorques() {
	validateRobotAndTasks();

	std::vector<Eigen::VectorXd> task_torques;
	task_torques.reserve(_tasks.size());
	for (auto& task : _tasks) {
		task_torques.push_back(task->computeTorques());
	}

	return computeTorques(task_torques);
}

Eigen::VectorXd MultiTaskHandler::computeTorques(
	const std::vector<Eigen::VectorXd>& task_torques) {
	validateRobotAndTasks();
	return computeTorques(buildTaskInputs(task_torques), taskModelMassInverse());
}

std::vector<MultiTaskHandler::TaskInput> MultiTaskHandler::buildTaskInputs(
	const std::vector<Eigen::VectorXd>& task_torques) const {
	validateRobotAndTasks();
	if (task_torques.size() != _tasks.size()) {
		throw std::invalid_argument(
			"MultiTaskHandler received a task torque vector with the wrong "
			"number of entries");
	}

	std::vector<TaskInput> task_inputs;
	task_inputs.reserve(_tasks.size());
	for (size_t i = 0; i < _tasks.size(); ++i) {
		task_inputs.push_back(buildTaskInput(*_tasks[i], task_torques[i]));
	}
	return task_inputs;
}

MultiTaskHandler::TaskInput MultiTaskHandler::buildTaskInput(
	const MotionForceTask& task, const Eigen::VectorXd& task_torque) const {
	const int dof = task.getConstRobotModel()->dof();
	if (task_torque.size() != dof) {
		throw std::invalid_argument(
			"Task torque size is inconsistent with robot dof in "
			"MultiTaskHandler");
	}

	const SingularityHandler& singularity_handler =
		task.getSingularityHandler();

	TaskInput task_input;
	task_input.name = task.getTaskName();
	task_input.torque = task_torque;
	task_input.non_singular_nullspace =
		singularity_handler.getNonSingularNullspace();

	if (task_input.non_singular_nullspace.rows() != dof ||
		task_input.non_singular_nullspace.cols() != dof) {
		throw std::invalid_argument(
			"MotionForceTask singularity model has not been updated before "
			"MultiTaskHandler::computeTorques");
	}

	if (singularity_handler.isFullySingularTask()) {
		task_input.non_singular_jacobian = Eigen::MatrixXd::Zero(0, dof);
	} else {
		task_input.non_singular_jacobian =
			singularity_handler.getNonSingularJacobian();
	}

	const int num_singularities = singularity_handler.getNumSingularities();
	if (num_singularities > 0) {
		const Eigen::MatrixXd& singular_joint_range =
			singularity_handler.getSingularJointTaskRange();
		if (singular_joint_range.rows() != dof ||
			singular_joint_range.cols() < num_singularities) {
			throw std::invalid_argument(
				"MotionForceTask singular joint range size is inconsistent "
				"with robot dof in MultiTaskHandler");
		}
		task_input.singular_joint_directions =
			singular_joint_range.leftCols(num_singularities);
	} else {
		task_input.singular_joint_directions =
			Eigen::MatrixXd::Zero(dof, 0);
	}

	return task_input;
}

Eigen::VectorXd MultiTaskHandler::computeTorques(
	const std::vector<TaskInput>& task_inputs,
	const Eigen::MatrixXd& M_inv) {
	if (M_inv.rows() != M_inv.cols()) {
		throw std::invalid_argument(
			"M_inv must be square in MultiTaskHandler::computeTorques");
	}

	const int dof = M_inv.rows();
	_diagnostics = Diagnostics();

	std::vector<Eigen::MatrixXd> augmented_jacobians;
	augmented_jacobians.reserve(task_inputs.size());

	Eigen::VectorXd gamma_ind = Eigen::VectorXd::Zero(dof);
	int total_rows = 0;
	for (const auto& task_input : task_inputs) {
		if (task_input.torque.size() != dof) {
			throw std::invalid_argument(
				"Task torque size is inconsistent with M_inv in "
				"MultiTaskHandler::computeTorques");
		}
		Eigen::MatrixXd J_star_i =
			buildAugmentedJacobian(task_input, M_inv);
		total_rows += J_star_i.rows();
		augmented_jacobians.push_back(J_star_i);
		gamma_ind += task_input.torque;
	}

	_diagnostics.gamma_ind_norm = gamma_ind.norm();

	if (total_rows == 0) {
		_diagnostics.eigenvalues.resize(0);
		_diagnostics.retention_gains.resize(0);
		_diagnostics.H.resize(0, 0);
		_diagnostics.D.resize(0, 0);
		_diagnostics.K.resize(0, 0);
		_stacked_tasks_nullspace =
			Eigen::MatrixXd::Identity(dof, dof);
		return gamma_ind;
	}

	Eigen::MatrixXd J_star = Eigen::MatrixXd::Zero(total_rows, dof);
	Eigen::MatrixXd D = Eigen::MatrixXd::Zero(total_rows, total_rows);
	Eigen::VectorXd a_self = Eigen::VectorXd::Zero(total_rows);

	int offset = 0;
	for (size_t i = 0; i < augmented_jacobians.size(); ++i) {
		const Eigen::MatrixXd& J_star_i = augmented_jacobians[i];
		const int rows = J_star_i.rows();
		if (rows == 0) {
			continue;
		}

		J_star.block(offset, 0, rows, dof) = J_star_i;
		const Eigen::MatrixXd D_i =
			symmetrize(J_star_i * M_inv * J_star_i.transpose());
		D.block(offset, offset, rows, rows) = D_i;
		a_self.segment(offset, rows) =
			J_star_i * M_inv * task_inputs[i].torque;
		offset += rows;
	}

	const Eigen::MatrixXd H =
		symmetrize(J_star * M_inv * J_star.transpose());
	D = symmetrize(D);

	Eigen::MatrixXd D_sqrt =
		Eigen::MatrixXd::Zero(total_rows, total_rows);
	Eigen::MatrixXd D_inv_sqrt =
		Eigen::MatrixXd::Zero(total_rows, total_rows);

	offset = 0;
	for (const auto& J_star_i : augmented_jacobians) {
		const int rows = J_star_i.rows();
		if (rows == 0) {
			continue;
		}
		const Eigen::MatrixXd D_i = D.block(offset, offset, rows, rows);
		D_sqrt.block(offset, offset, rows, rows) =
			symmetricMatrixPower(D_i, 0.5);
		D_inv_sqrt.block(offset, offset, rows, rows) =
			symmetricMatrixPower(D_i, -0.5);
		offset += rows;
	}

	const Eigen::MatrixXd K =
		symmetrize(D_inv_sqrt * H * D_inv_sqrt);
	Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig_solver(K);
	if (eig_solver.info() != Eigen::Success) {
		throw std::runtime_error(
			"Eigen decomposition failed in MultiTaskHandler");
	}

	const Eigen::VectorXd eigenvalues = eig_solver.eigenvalues();
	const Eigen::MatrixXd U = eig_solver.eigenvectors();
	const Eigen::VectorXd alpha = computeRetentionGains(eigenvalues);

	const Eigen::MatrixXd P_K =
		symmetrize(U * alpha.asDiagonal() * U.transpose());
	const Eigen::VectorXd a_target = D_sqrt * P_K * D_inv_sqrt * a_self;
	const Eigen::VectorXd a_sum = J_star * M_inv * gamma_ind;

	const Eigen::VectorXd delta_a = a_target - a_sum;
	const Eigen::VectorXd h_dagger_delta =
		solveWithSymmetricPseudoinverse(H, delta_a);
	const Eigen::VectorXd gamma_cross =
		J_star.transpose() * h_dagger_delta;

	_diagnostics.eigenvalues = eigenvalues;
	_diagnostics.retention_gains = alpha;
	_diagnostics.H = H;
	_diagnostics.D = D;
	_diagnostics.K = K;
	_diagnostics.gamma_cross_norm = gamma_cross.norm();
	_stacked_tasks_nullspace =
		alphaAwareDynamicallyConsistentNullspace(
			J_star, D_inv_sqrt, U, eigenvalues, alpha, M_inv);

	return gamma_ind + gamma_cross;
}

Eigen::MatrixXd MultiTaskHandler::buildAugmentedJacobian(
	const TaskInput& task_input, const Eigen::MatrixXd& M_inv,
	const bool update_diagnostics) {
	const int dof = M_inv.rows();
	const int non_singular_rows = task_input.non_singular_jacobian.rows();
	const int singular_rows = task_input.singular_joint_directions.cols();

	if (task_input.non_singular_jacobian.cols() != dof) {
		throw std::invalid_argument(
			"TaskInput non-singular Jacobian has inconsistent column size");
	}
	if (task_input.singular_joint_directions.rows() != dof) {
		throw std::invalid_argument(
			"TaskInput singular joint directions have inconsistent row size");
	}
	if (task_input.non_singular_nullspace.rows() != dof ||
		task_input.non_singular_nullspace.cols() != dof) {
		throw std::invalid_argument(
			"TaskInput non-singular nullspace has inconsistent size");
	}

	Eigen::MatrixXd singular_jacobian =
		Eigen::MatrixXd::Zero(singular_rows, dof);
	if (singular_rows > 0) {
		singular_jacobian =
			task_input.singular_joint_directions.transpose() *
			task_input.non_singular_nullspace;

		if (update_diagnostics && non_singular_rows > 0) {
			const double orthogonality_error =
				(task_input.non_singular_jacobian * M_inv *
				 singular_jacobian.transpose())
					.norm();
			_diagnostics.max_orthogonality_error =
				std::max(_diagnostics.max_orthogonality_error,
						 orthogonality_error);
			if (orthogonality_error > _orthogonality_tolerance) {
				_diagnostics.orthogonality_verified = false;
				if (_strict_orthogonality_check) {
					throw std::runtime_error(
						"MultiTaskHandler orthogonality check failed for " +
						task_input.name);
				}
			}
		}
	}

	Eigen::MatrixXd J_star =
		Eigen::MatrixXd::Zero(non_singular_rows + singular_rows, dof);
	if (non_singular_rows > 0) {
		J_star.topRows(non_singular_rows) =
			task_input.non_singular_jacobian;
	}
	if (singular_rows > 0) {
		J_star.bottomRows(singular_rows) = singular_jacobian;
	}

	return J_star;
}

Eigen::VectorXd MultiTaskHandler::computeRetentionGains(
	const Eigen::VectorXd& eigenvalues) const {
	Eigen::VectorXd retention_gains =
		Eigen::VectorXd::Zero(eigenvalues.size());
	for (int i = 0; i < eigenvalues.size(); ++i) {
		retention_gains(i) =
			computeRetentionGain(eigenvalues(i), _retention_low_threshold,
								 _retention_high_threshold, _blend_sharpness);
	}
	return retention_gains;
}

Eigen::MatrixXd MultiTaskHandler::alphaAwareDynamicallyConsistentNullspace(
	const Eigen::MatrixXd& task_jacobian,
	const Eigen::MatrixXd& D_inv_sqrt,
	const Eigen::MatrixXd& eigenvectors,
	const Eigen::VectorXd& eigenvalues,
	const Eigen::VectorXd& retention_gains,
	const Eigen::MatrixXd& M_inv) const {
	if (M_inv.rows() != M_inv.cols()) {
		throw std::invalid_argument(
			"M_inv must be square in alphaAwareDynamicallyConsistentNullspace");
	}
	if (task_jacobian.cols() != M_inv.rows()) {
		throw std::invalid_argument(
			"Task Jacobian has inconsistent column size in "
			"alphaAwareDynamicallyConsistentNullspace");
	}
	if (D_inv_sqrt.rows() != task_jacobian.rows() ||
		D_inv_sqrt.cols() != task_jacobian.rows()) {
		throw std::invalid_argument(
			"D_inv_sqrt has inconsistent size in "
			"alphaAwareDynamicallyConsistentNullspace");
	}
	if (eigenvectors.rows() != task_jacobian.rows() ||
		eigenvectors.cols() != task_jacobian.rows() ||
		eigenvalues.size() != task_jacobian.rows() ||
		retention_gains.size() != task_jacobian.rows()) {
		throw std::invalid_argument(
			"Retained-mode eigensystem has inconsistent size in "
			"alphaAwareDynamicallyConsistentNullspace");
	}

	const int dof = M_inv.rows();
	if (task_jacobian.rows() == 0) {
		return Eigen::MatrixXd::Identity(dof, dof);
	}

	const double max_abs_eigenvalue =
		eigenvalues.cwiseAbs().maxCoeff();
	const double threshold =
		_pseudoinverse_threshold * std::max(1.0, max_abs_eigenvalue);
	Eigen::VectorXd retained_inverse =
		Eigen::VectorXd::Zero(eigenvalues.size());
	for (int i = 0; i < eigenvalues.size(); ++i) {
		const double lambda = eigenvalues(i);
		if (std::abs(lambda) <= threshold) {
			continue;
		}
		retained_inverse(i) = retention_gains(i) / lambda;
	}

	const Eigen::MatrixXd H_retained_dagger =
		symmetrize(D_inv_sqrt * eigenvectors *
				   retained_inverse.asDiagonal() *
				   eigenvectors.transpose() * D_inv_sqrt);
	const Eigen::MatrixXd Jbar =
		M_inv * task_jacobian.transpose() * H_retained_dagger;

	return Eigen::MatrixXd::Identity(dof, dof) - Jbar * task_jacobian;
}

Eigen::MatrixXd MultiTaskHandler::symmetricMatrixPower(
	const Eigen::MatrixXd& matrix, const double exponent) const {
	if (matrix.rows() != matrix.cols()) {
		throw std::invalid_argument(
			"Matrix must be square in MultiTaskHandler::symmetricMatrixPower");
	}
	if (matrix.rows() == 0) {
		return matrix;
	}

	const Eigen::MatrixXd symmetric_matrix = symmetrize(matrix);
	Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig_solver(
		symmetric_matrix);
	if (eig_solver.info() != Eigen::Success) {
		throw std::runtime_error(
			"Eigen decomposition failed in symmetricMatrixPower");
	}

	const Eigen::VectorXd eigenvalues = eig_solver.eigenvalues();
	const Eigen::MatrixXd eigenvectors = eig_solver.eigenvectors();
	const double max_abs_eigenvalue =
		eigenvalues.cwiseAbs().maxCoeff();
	const double threshold =
		_pseudoinverse_threshold * std::max(1.0, max_abs_eigenvalue);

	Eigen::VectorXd powered = Eigen::VectorXd::Zero(eigenvalues.size());
	for (int i = 0; i < eigenvalues.size(); ++i) {
		const double lambda = eigenvalues(i);
		if (lambda <= threshold) {
			powered(i) = 0.0;
		} else {
			powered(i) = std::pow(lambda, exponent);
		}
	}

	return symmetrize(eigenvectors * powered.asDiagonal() *
					  eigenvectors.transpose());
}

Eigen::VectorXd MultiTaskHandler::solveWithSymmetricPseudoinverse(
	const Eigen::MatrixXd& matrix, const Eigen::VectorXd& rhs) const {
	if (matrix.rows() != matrix.cols() || matrix.rows() != rhs.size()) {
		throw std::invalid_argument(
			"Invalid dimensions in MultiTaskHandler symmetric pseudoinverse "
			"solve");
	}
	if (matrix.rows() == 0) {
		return Eigen::VectorXd::Zero(0);
	}

	const Eigen::MatrixXd symmetric_matrix = symmetrize(matrix);
	Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig_solver(
		symmetric_matrix);
	if (eig_solver.info() != Eigen::Success) {
		throw std::runtime_error(
			"Eigen decomposition failed in symmetric pseudoinverse solve");
	}

	const Eigen::VectorXd eigenvalues = eig_solver.eigenvalues();
	const Eigen::MatrixXd eigenvectors = eig_solver.eigenvectors();
	const double max_abs_eigenvalue =
		eigenvalues.cwiseAbs().maxCoeff();
	const double threshold =
		_pseudoinverse_threshold * std::max(1.0, max_abs_eigenvalue);

	Eigen::VectorXd solution = Eigen::VectorXd::Zero(rhs.size());
	for (int i = 0; i < eigenvalues.size(); ++i) {
		const double lambda = eigenvalues(i);
		if (std::abs(lambda) <= threshold) {
			continue;
		}
		const Eigen::VectorXd direction = eigenvectors.col(i);
		solution += direction * (direction.dot(rhs) / lambda);
	}

	return solution;
}

Eigen::MatrixXd MultiTaskHandler::symmetrize(
	const Eigen::MatrixXd& matrix) const {
	if (matrix.rows() != matrix.cols()) {
		throw std::invalid_argument(
			"Matrix must be square in MultiTaskHandler::symmetrize");
	}
	return 0.5 * (matrix + matrix.transpose());
}

double MultiTaskHandler::computeRetentionGain(
	const double eigenvalue, const double low_threshold,
	const double high_threshold, const double blend_sharpness) {
	if (low_threshold < 0.0 || high_threshold <= low_threshold) {
		throw std::invalid_argument(
			"Retention thresholds must satisfy 0 <= low < high");
	}
	if (blend_sharpness < 1.0 || !std::isfinite(blend_sharpness)) {
		throw std::invalid_argument(
			"Blend sharpness must be finite and >= 1");
	}

	if (eigenvalue <= low_threshold) {
		return 0.0;
	}
	if (eigenvalue >= high_threshold) {
		return 1.0;
	}

	const double x =
		(eigenvalue - low_threshold) /
		(high_threshold - low_threshold);
	double shaped_x = x;
	if (blend_sharpness > 1.0) {
		const double a = std::pow(x, blend_sharpness);
		const double b = std::pow(1.0 - x, blend_sharpness);
		shaped_x = (a + b > std::numeric_limits<double>::epsilon())
					   ? a / (a + b)
					   : x;
	}

	return shaped_x * shaped_x * (3.0 - 2.0 * shaped_x);
}

} /* namespace SaiPrimitives */
