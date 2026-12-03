#include "SaiPrimitivesCommonDefinitions.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

using namespace Eigen;

namespace SaiPrimitives {

namespace {

VectorXd closestConditionBoundedEigenvalues(
	const VectorXd& eigenvalues,
	const double max_condition_number,
	const double min_eigenvalue) {
	constexpr int kMaxIterations = 40;
	constexpr double kRelativeIntervalTolerance = 1e-10;

	const double floor =
		std::max(min_eigenvalue, std::numeric_limits<double>::epsilon());
	VectorXd positive_eigenvalues = eigenvalues.cwiseMax(floor);

	const double current_condition =
		positive_eigenvalues.maxCoeff() / positive_eigenvalues.minCoeff();
	if (current_condition <= max_condition_number) {
		return positive_eigenvalues;
	}

	double lower =
		std::max(floor, positive_eigenvalues(0) / max_condition_number);
	double upper =
		std::max(lower, positive_eigenvalues(eigenvalues.size() - 1));

	auto objectiveDerivative = [&](const double interval_min) {
		const double interval_max = max_condition_number * interval_min;
		double derivative = 0.0;
		for (int i = 0; i < positive_eigenvalues.size(); ++i) {
			if (positive_eigenvalues(i) < interval_min) {
				derivative += interval_min - positive_eigenvalues(i);
			} else if (positive_eigenvalues(i) > interval_max) {
				derivative += max_condition_number *
							  (interval_max - positive_eigenvalues(i));
			}
		}
		return derivative;
	};

	for (int i = 0; i < kMaxIterations; ++i) {
		const double mid = 0.5 * (lower + upper);
		if (upper - lower <=
			kRelativeIntervalTolerance * std::max(1.0, std::abs(mid))) {
			break;
		}

		if (objectiveDerivative(mid) < 0.0) {
			lower = mid;
		} else {
			upper = mid;
		}
	}

	const double alpha = 0.5 * (lower + upper);
	const double regularized_max_eigenvalue =
		max_condition_number * alpha;
	return positive_eigenvalues
		.cwiseMax(alpha)
		.cwiseMin(regularized_max_eigenvalue);
}

void validateConditionBoundedMatrixInput(
	const MatrixXd& matrix,
	const double max_condition_number,
	const double min_eigenvalue,
	const char* function_name) {
	if (matrix.rows() != matrix.cols()) {
		throw std::invalid_argument(
			std::string(function_name) + " requires a square matrix");
	}
	if (!matrix.array().isFinite().all()) {
		throw std::invalid_argument(
			std::string(function_name) + " received non-finite entries");
	}
	if (!std::isfinite(max_condition_number) ||
		max_condition_number < 1.0) {
		throw std::invalid_argument(
			std::string(function_name) +
			" requires max_condition_number >= 1");
	}
	if (!std::isfinite(min_eigenvalue) || min_eigenvalue < 0.0) {
		throw std::invalid_argument(
			std::string(function_name) +
			" requires a non-negative min_eigenvalue");
	}
}

MatrixXd symmetrize(const MatrixXd& matrix) {
	return 0.5 * (matrix + matrix.transpose());
}

MatrixXd symmetricPseudoInverse(
	const MatrixXd& matrix,
	const double tolerance) {
	SelfAdjointEigenSolver<MatrixXd> eig_solver(symmetrize(matrix));
	if (eig_solver.info() != Success) {
		throw std::runtime_error(
			"Eigen decomposition failed in symmetricPseudoInverse");
	}

	const VectorXd eigenvalues = eig_solver.eigenvalues();
	VectorXd inverse_eigenvalues = VectorXd::Zero(eigenvalues.size());
	for (int i = 0; i < eigenvalues.size(); ++i) {
		if (std::abs(eigenvalues(i)) > tolerance) {
			inverse_eigenvalues(i) = 1.0 / eigenvalues(i);
		}
	}
	return eig_solver.eigenvectors() * inverse_eigenvalues.asDiagonal() *
		   eig_solver.eigenvectors().transpose();
}

}  // namespace

VectorXd extractKpFromGainVector(const std::vector<PIDGains>& gains) {
	VectorXd kp(gains.size());
	for (int i = 0; i < gains.size(); ++i) {
		kp(i) = gains[i].kp;
	}
	return kp;
}

VectorXd extractKvFromGainVector(const std::vector<PIDGains>& gains) {
	VectorXd kv(gains.size());
	for (int i = 0; i < gains.size(); ++i) {
		kv(i) = gains[i].kv;
	}
	return kv;
}

VectorXd extractKiFromGainVector(const std::vector<PIDGains>& gains) {
	VectorXd ki(gains.size());
	for (int i = 0; i < gains.size(); ++i) {
		ki(i) = gains[i].ki;
	}
	return ki;
}

MatrixXd conditionNumberBoundedMatrix(
	const MatrixXd& matrix,
	const double max_condition_number,
	const double min_eigenvalue) {
	validateConditionBoundedMatrixInput(
		matrix, max_condition_number, min_eigenvalue,
		"conditionNumberBoundedMatrix");

	if (matrix.rows() == 0) {
		return matrix;
	}

	const MatrixXd symmetric_matrix = 0.5 * (matrix + matrix.transpose());
	SelfAdjointEigenSolver<MatrixXd> eig_solver(symmetric_matrix);
	if (eig_solver.info() != Success) {
		throw std::runtime_error(
			"Eigen decomposition failed in conditionNumberBoundedMatrix");
	}

	const VectorXd eigenvalues = eig_solver.eigenvalues();
	const double floor =
		std::max(min_eigenvalue, std::numeric_limits<double>::epsilon());
	if (eigenvalues.minCoeff() <= -floor) {
		throw std::invalid_argument(
			"conditionNumberBoundedMatrix requires a positive-definite "
			"matrix");
	}

	const VectorXd bounded_eigenvalues =
		closestConditionBoundedEigenvalues(
			eigenvalues, max_condition_number, min_eigenvalue);
	return eig_solver.eigenvectors() * bounded_eigenvalues.asDiagonal() *
		   eig_solver.eigenvectors().transpose();
}

MatrixXd conditionNumberBoundedInverse(
	const MatrixXd& matrix,
	const double max_condition_number,
	const double min_eigenvalue) {
	validateConditionBoundedMatrixInput(
		matrix, max_condition_number, min_eigenvalue,
		"conditionNumberBoundedInverse");

	if (matrix.rows() == 0) {
		return matrix;
	}

	const MatrixXd symmetric_matrix = 0.5 * (matrix + matrix.transpose());
	SelfAdjointEigenSolver<MatrixXd> eig_solver(symmetric_matrix);
	if (eig_solver.info() != Success) {
		throw std::runtime_error(
			"Eigen decomposition failed in conditionNumberBoundedInverse");
	}

	const VectorXd eigenvalues = eig_solver.eigenvalues();
	const double floor =
		std::max(min_eigenvalue, std::numeric_limits<double>::epsilon());
	if (eigenvalues.minCoeff() <= -floor) {
		throw std::invalid_argument(
			"conditionNumberBoundedInverse requires a positive-definite "
			"matrix");
	}

	const VectorXd bounded_eigenvalues =
		closestConditionBoundedEigenvalues(
			eigenvalues, max_condition_number, min_eigenvalue);
	return eig_solver.eigenvectors() *
		   bounded_eigenvalues.cwiseInverse().asDiagonal() *
		   eig_solver.eigenvectors().transpose();
}

MatrixXd taskInertiaMatrixWithMassInverse(
	const MatrixXd& task_jacobian,
	const MatrixXd& mass_inverse,
	const double tolerance) {
	if (mass_inverse.rows() != mass_inverse.cols()) {
		throw std::invalid_argument(
			"taskInertiaMatrixWithMassInverse requires a square mass inverse");
	}
	if (task_jacobian.cols() != mass_inverse.rows()) {
		throw std::invalid_argument(
			"Jacobian size inconsistent with mass inverse in "
			"taskInertiaMatrixWithMassInverse");
	}

	const int task_dof = task_jacobian.rows();
	if (task_dof == 0) {
		return MatrixXd::Zero(0, 0);
	}

	const MatrixXd lambda_inv =
		symmetrize(task_jacobian * mass_inverse * task_jacobian.transpose());
	Eigen::LLT<MatrixXd> llt(lambda_inv);
	if (llt.info() == Eigen::Success) {
		return llt.solve(MatrixXd::Identity(task_dof, task_dof));
	}

	return symmetricPseudoInverse(lambda_inv, tolerance);
}

MatrixXd dynConsistentInverseJacobianWithMassInverse(
	const MatrixXd& task_jacobian,
	const MatrixXd& mass_inverse,
	const double tolerance) {
	return mass_inverse * task_jacobian.transpose() *
		   taskInertiaMatrixWithMassInverse(
			   task_jacobian, mass_inverse, tolerance);
}

MatrixXd nullspaceMatrixWithMassInverse(
	const MatrixXd& task_jacobian,
	const MatrixXd& mass_inverse,
	const double tolerance) {
	const MatrixXd Jbar = dynConsistentInverseJacobianWithMassInverse(
		task_jacobian, mass_inverse, tolerance);
	return MatrixXd::Identity(mass_inverse.rows(), mass_inverse.rows()) -
		   Jbar * task_jacobian;
}

SaiModel::OpSpaceMatrices operationalSpaceMatricesWithMassInverse(
	const MatrixXd& task_jacobian,
	const MatrixXd& mass_inverse,
	const double tolerance) {
	const MatrixXd Lambda = taskInertiaMatrixWithMassInverse(
		task_jacobian, mass_inverse, tolerance);
	const MatrixXd Jbar = mass_inverse * task_jacobian.transpose() * Lambda;
	const MatrixXd N =
		MatrixXd::Identity(mass_inverse.rows(), mass_inverse.rows()) -
		Jbar * task_jacobian;
	return SaiModel::OpSpaceMatrices(task_jacobian, Lambda, Jbar, N);
}

}  // namespace SaiPrimitives
