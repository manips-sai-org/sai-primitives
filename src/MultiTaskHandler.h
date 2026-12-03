/*
 * MultiTaskHandler.h
 *
 * Equal-priority coordination for multiple MotionForceTask instances.
 */

#ifndef SAI_PRIMITIVES_MULTI_TASK_HANDLER_H_
#define SAI_PRIMITIVES_MULTI_TASK_HANDLER_H_

#include <Eigen/Dense>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "SaiModel.h"
#include "tasks/MotionForceTask.h"

namespace SaiPrimitives {

class MultiTaskHandler {
public:
	struct DefaultParameters {
		static constexpr double retention_low_threshold = 0.05;
		static constexpr double retention_high_threshold = 0.20;
		static constexpr double blend_sharpness = 1.0;
		static constexpr double pseudoinverse_threshold = 1e-9;
		static constexpr double orthogonality_tolerance = 1e-8;
		static constexpr bool strict_orthogonality_check = false;
	};

	struct TaskInput {
		Eigen::MatrixXd non_singular_jacobian;
		Eigen::MatrixXd singular_joint_directions;
		Eigen::MatrixXd non_singular_nullspace;
		Eigen::VectorXd torque;
		std::string name;
	};

	struct Diagnostics {
		Eigen::VectorXd eigenvalues;
		Eigen::VectorXd retention_gains;
		Eigen::MatrixXd H;
		Eigen::MatrixXd D;
		Eigen::MatrixXd K;
		double gamma_ind_norm = 0.0;
		double gamma_cross_norm = 0.0;
		double max_orthogonality_error = 0.0;
		bool orthogonality_verified = true;
	};

	MultiTaskHandler();

	MultiTaskHandler(std::shared_ptr<SaiModel::SaiModel>& robot,
					 std::vector<std::shared_ptr<MotionForceTask>>& tasks);

	void setTasks(std::vector<std::shared_ptr<MotionForceTask>>& tasks);

	void setTaskProjection(const Eigen::MatrixXd& task_projection);
	const Eigen::MatrixXd& getTaskProjection() const {
		return _task_projection;
	}

	void setRetentionThresholds(const double low_threshold,
								const double high_threshold);
	std::pair<double, double> getRetentionThresholds() const {
		return {_retention_low_threshold, _retention_high_threshold};
	}

	void setBlendSharpness(const double blend_sharpness);
	double getBlendSharpness() const { return _blend_sharpness; }

	void setPseudoinverseThreshold(const double threshold);
	double getPseudoinverseThreshold() const {
		return _pseudoinverse_threshold;
	}

	void setOrthogonalityTolerance(const double tolerance);
	double getOrthogonalityTolerance() const {
		return _orthogonality_tolerance;
	}

	void setStrictOrthogonalityCheck(const bool enabled) {
		_strict_orthogonality_check = enabled;
	}
	bool getStrictOrthogonalityCheck() const {
		return _strict_orthogonality_check;
	}

	void updateTaskModels();

	const Eigen::MatrixXd& getStackedTasksNullspace() const {
		return _stacked_tasks_nullspace;
	}

	Eigen::VectorXd computeTorques();
	Eigen::VectorXd computeTorques(
		const std::vector<Eigen::VectorXd>& task_torques);
	Eigen::VectorXd computeTorques(const std::vector<TaskInput>& task_inputs,
								   const Eigen::MatrixXd& M_inv);

	std::vector<TaskInput> buildTaskInputs(
		const std::vector<Eigen::VectorXd>& task_torques) const;

	const Diagnostics& getDiagnostics() const { return _diagnostics; }

	static double computeRetentionGain(const double eigenvalue,
									   const double low_threshold,
									   const double high_threshold,
									   const double blend_sharpness = 1.0);

private:
	void validateRobotAndTasks() const;
	const Eigen::MatrixXd& taskModelMassInverse() const;
	void updateStackedTasksNullspace();
	TaskInput buildTaskInput(const MotionForceTask& task,
							 const Eigen::VectorXd& task_torque) const;
	Eigen::MatrixXd buildAugmentedJacobian(const TaskInput& task_input,
										   const Eigen::MatrixXd& M_inv,
										   const bool update_diagnostics = true);
	Eigen::VectorXd computeRetentionGains(
		const Eigen::VectorXd& eigenvalues) const;
	Eigen::MatrixXd alphaAwareDynamicallyConsistentNullspace(
		const Eigen::MatrixXd& task_jacobian,
		const Eigen::MatrixXd& D_inv_sqrt,
		const Eigen::MatrixXd& eigenvectors,
		const Eigen::VectorXd& eigenvalues,
		const Eigen::VectorXd& retention_gains,
		const Eigen::MatrixXd& M_inv) const;
	Eigen::MatrixXd symmetricMatrixPower(const Eigen::MatrixXd& matrix,
										 const double exponent) const;
	Eigen::VectorXd solveWithSymmetricPseudoinverse(
		const Eigen::MatrixXd& matrix, const Eigen::VectorXd& rhs) const;
	Eigen::MatrixXd symmetrize(const Eigen::MatrixXd& matrix) const;

	std::shared_ptr<SaiModel::SaiModel> _robot;
	std::vector<std::shared_ptr<MotionForceTask>> _tasks;

	double _retention_low_threshold;
	double _retention_high_threshold;
	double _blend_sharpness;
	double _pseudoinverse_threshold;
	double _orthogonality_tolerance;
	bool _strict_orthogonality_check;

	Diagnostics _diagnostics;
	Eigen::MatrixXd _stacked_tasks_nullspace;
	Eigen::MatrixXd _task_projection;
};

} /* namespace SaiPrimitives */

#endif /* SAI_PRIMITIVES_MULTI_TASK_HANDLER_H_ */
