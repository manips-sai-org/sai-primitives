#ifndef SAI_PRIMITIVES_COMMON_DEFINITIONS_H_
#define SAI_PRIMITIVES_COMMON_DEFINITIONS_H_

#include <Eigen/Dense>
#include <vector>

#include "SaiModel.h"

namespace SaiPrimitives {

constexpr double kDefaultBoundedConditionNumberMaxConditionNumber = 100.0;

/**
 * @brief Enum to define the type of dynamic decoupling to be used in the
 * impedance controller
 *
 */
enum DynamicDecouplingType {
	FULL_DYNAMIC_DECOUPLING,	// use the real Mass matrix
	BOUNDED_INERTIA_ESTIMATES,	// use a Mass matrix computed from
								// saturating the minimal values of the Mass
								// Matrix
	BOUNDED_CONDITION_NUMBER,	// use the mass matrix with bounded condition
								// number
	IMPEDANCE,					// use Identity for the Mass matrix
};

/**
 * @brief structure to store the gains of a PID controller
 * 
 */
struct PIDGains {
	double kp;
	double kv;
	double ki;

	PIDGains(double kp, double kv, double ki) : kp(kp), kv(kv), ki(ki) {}
};

/// @brief get a vector of P gains from a vector of PIDGains
Eigen::VectorXd extractKpFromGainVector(const std::vector<PIDGains>& gains);
/// @brief get a vector of D gains from a vector of PIDGains
Eigen::VectorXd extractKvFromGainVector(const std::vector<PIDGains>& gains);
/// @brief get a vector of I gains from a vector of PIDGains
Eigen::VectorXd extractKiFromGainVector(const std::vector<PIDGains>& gains);

/**
 * @brief Returns a symmetric positive-definite matrix whose eigenvalues are
 * the closest condition-number-bounded version of the input matrix eigenvalues.
 */
Eigen::MatrixXd conditionNumberBoundedMatrix(
	const Eigen::MatrixXd& matrix,
	const double max_condition_number =
		kDefaultBoundedConditionNumberMaxConditionNumber,
	const double min_eigenvalue = 0.0);

/**
 * @brief Returns the inverse of conditionNumberBoundedMatrix(matrix, ...).
 */
Eigen::MatrixXd conditionNumberBoundedInverse(
	const Eigen::MatrixXd& matrix,
	const double max_condition_number =
		kDefaultBoundedConditionNumberMaxConditionNumber,
	const double min_eigenvalue = 0.0);

Eigen::MatrixXd taskInertiaMatrixWithMassInverse(
	const Eigen::MatrixXd& task_jacobian,
	const Eigen::MatrixXd& mass_inverse,
	const double tolerance = 1e-9);

Eigen::MatrixXd dynConsistentInverseJacobianWithMassInverse(
	const Eigen::MatrixXd& task_jacobian,
	const Eigen::MatrixXd& mass_inverse,
	const double tolerance = 1e-9);

Eigen::MatrixXd nullspaceMatrixWithMassInverse(
	const Eigen::MatrixXd& task_jacobian,
	const Eigen::MatrixXd& mass_inverse,
	const double tolerance = 1e-9);

SaiModel::OpSpaceMatrices operationalSpaceMatricesWithMassInverse(
	const Eigen::MatrixXd& task_jacobian,
	const Eigen::MatrixXd& mass_inverse,
	const double tolerance = 1e-9);

}  // namespace SaiPrimitives

#endif	// SAI_PRIMITIVES_COMMON_DEFINITIONS_H_
