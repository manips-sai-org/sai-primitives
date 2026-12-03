#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "MultiTaskHandler.h"
#include "helper_modules/SaiPrimitivesCommonDefinitions.h"

#include <Eigen/Dense>
#include <cmath>
#include <string>
#include <vector>

using Eigen::MatrixXd;
using Eigen::VectorXd;
using SaiPrimitives::MultiTaskHandler;

namespace {

constexpr double kTol = 1e-9;

MultiTaskHandler::TaskInput makeTask(const MatrixXd& J_ns,
									 const MatrixXd& V_s,
									 const MatrixXd& N_ns,
									 const VectorXd& gamma,
									 const std::string& name) {
	MultiTaskHandler::TaskInput task_input;
	task_input.non_singular_jacobian = J_ns;
	task_input.singular_joint_directions = V_s;
	task_input.non_singular_nullspace = N_ns;
	task_input.torque = gamma;
	task_input.name = name;
	return task_input;
}

MatrixXd emptySingularDirections(const int dof) {
	return MatrixXd::Zero(dof, 0);
}

void checkApproxVector(const VectorXd& actual, const VectorXd& expected,
					   const double tol = kTol) {
	REQUIRE(actual.size() == expected.size());
	CHECK((actual - expected).norm() < tol);
}

}  // namespace

TEST_CASE("MultiTaskHandler keeps decoupled tasks unchanged") {
	const MatrixXd M_inv = MatrixXd::Identity(2, 2);
	const MatrixXd N = MatrixXd::Identity(2, 2);

	MatrixXd J1(1, 2);
	J1 << 1.0, 0.0;
	VectorXd gamma1(2);
	gamma1 << 2.0, 0.0;

	MatrixXd J2(1, 2);
	J2 << 0.0, 1.0;
	VectorXd gamma2(2);
	gamma2 << 0.0, -3.0;

	MultiTaskHandler handler;
	handler.setRetentionThresholds(0.05, 0.20);

	const VectorXd gamma = handler.computeTorques(
		{makeTask(J1, emptySingularDirections(2), N, gamma1, "x"),
		 makeTask(J2, emptySingularDirections(2), N, gamma2, "y")},
		M_inv);

	VectorXd expected(2);
	expected << 2.0, -3.0;
	checkApproxVector(gamma, expected);
	CHECK(handler.getDiagnostics().gamma_cross_norm < kTol);
	CHECK(handler.getDiagnostics().retention_gains.minCoeff() ==
		  doctest::Approx(1.0));
}

TEST_CASE("MultiTaskHandler removes coupling between nonsingular tasks") {
	const MatrixXd M_inv = MatrixXd::Identity(2, 2);
	const MatrixXd N = MatrixXd::Identity(2, 2);
	const double inv_sqrt_2 = 1.0 / std::sqrt(2.0);

	MatrixXd J1(1, 2);
	J1 << 1.0, 0.0;
	VectorXd gamma1(2);
	gamma1 << 1.0, 0.0;

	MatrixXd J2(1, 2);
	J2 << inv_sqrt_2, inv_sqrt_2;
	VectorXd gamma2(2);
	gamma2 << 0.0, 2.0;

	MultiTaskHandler handler;
	handler.setRetentionThresholds(0.05, 0.20);

	const std::vector<MultiTaskHandler::TaskInput> tasks = {
		makeTask(J1, emptySingularDirections(2), N, gamma1, "task_1"),
		makeTask(J2, emptySingularDirections(2), N, gamma2, "task_2")};
	const VectorXd gamma = handler.computeTorques(tasks, M_inv);

	MatrixXd J_star(2, 2);
	J_star << 1.0, 0.0, inv_sqrt_2, inv_sqrt_2;
	VectorXd a_self(2);
	a_self << (J1 * gamma1)(0), (J2 * gamma2)(0);

	checkApproxVector(J_star * gamma, a_self);
	CHECK(handler.getDiagnostics().gamma_cross_norm > 1e-6);
	CHECK(handler.getDiagnostics().retention_gains.minCoeff() ==
		  doctest::Approx(1.0));
}

TEST_CASE("MultiTaskHandler resolves shared torso bimanual cross singularity") {
	const MatrixXd M_inv = MatrixXd::Identity(3, 3);
	const MatrixXd N = MatrixXd::Identity(3, 3);

	MatrixXd J_left(1, 3);
	J_left << 0.0, 1.0, 0.0;
	MatrixXd J_right(1, 3);
	J_right << 0.0, 0.0, 1.0;

	MatrixXd V_torso(3, 1);
	V_torso << 1.0, 0.0, 0.0;

	VectorXd gamma_left(3);
	gamma_left << 1.0, 2.0, 0.0;
	VectorXd gamma_right(3);
	gamma_right << 1.0, 0.0, 3.0;

	MultiTaskHandler handler;
	handler.setRetentionThresholds(0.05, 0.20);

	const VectorXd gamma = handler.computeTorques(
		{makeTask(J_left, V_torso, N, gamma_left, "left_hand"),
		 makeTask(J_right, V_torso, N, gamma_right, "right_hand")},
		M_inv);

	VectorXd expected(3);
	expected << 1.0, 2.0, 3.0;
	checkApproxVector(gamma, expected);

	const auto& diagnostics = handler.getDiagnostics();
	CHECK(diagnostics.eigenvalues.minCoeff() < kTol);
	CHECK(diagnostics.retention_gains.minCoeff() == doctest::Approx(0.0));
	CHECK(diagnostics.gamma_cross_norm == doctest::Approx(1.0));
	CHECK(diagnostics.orthogonality_verified);
	CHECK(diagnostics.max_orthogonality_error < kTol);
}

TEST_CASE("MultiTaskHandler preserves individual singularity handling rows") {
	const MatrixXd M_inv = MatrixXd::Identity(3, 3);
	const MatrixXd N = MatrixXd::Identity(3, 3);

	MatrixXd J_ns(1, 3);
	J_ns << 1.0, 0.0, 0.0;
	MatrixXd V_s(3, 1);
	V_s << 0.0, 1.0, 0.0;
	VectorXd gamma_i(3);
	gamma_i << 4.0, 5.0, 6.0;

	MultiTaskHandler handler;
	handler.setRetentionThresholds(0.05, 0.20);

	const VectorXd gamma = handler.computeTorques(
		{makeTask(J_ns, V_s, N, gamma_i, "singular_task")}, M_inv);

	checkApproxVector(gamma, gamma_i);
	CHECK(handler.getDiagnostics().gamma_cross_norm < kTol);
	CHECK(handler.getDiagnostics().retention_gains.minCoeff() ==
		  doctest::Approx(1.0));
	CHECK(handler.getDiagnostics().orthogonality_verified);
}

TEST_CASE("MultiTaskHandler stacked nullspace uses retention gains") {
	const MatrixXd M_inv = MatrixXd::Identity(2, 2);
	const MatrixXd N = MatrixXd::Identity(2, 2);
	const double coupling = 0.15;
	const double orthogonal_component =
		std::sqrt(1.0 - coupling * coupling);

	MatrixXd J1(1, 2);
	J1 << 1.0, 0.0;
	MatrixXd J2(1, 2);
	J2 << coupling, orthogonal_component;

	VectorXd gamma = VectorXd::Zero(2);
	MultiTaskHandler handler;
	handler.setRetentionThresholds(0.8, 0.9);

	handler.computeTorques(
		{makeTask(J1, emptySingularDirections(2), N, gamma, "task_1"),
		 makeTask(J2, emptySingularDirections(2), N, gamma, "task_2")},
		M_inv);

	MatrixXd J_stack(2, 2);
	J_stack << 1.0, 0.0, coupling, orthogonal_component;
	const MatrixXd K = J_stack * J_stack.transpose();
	Eigen::SelfAdjointEigenSolver<MatrixXd> eig_solver(K);
	REQUIRE(eig_solver.info() == Eigen::Success);

	const VectorXd alpha = handler.getDiagnostics().retention_gains;
	CHECK(alpha.minCoeff() > 0.0);
	CHECK(alpha.minCoeff() < 1.0);
	CHECK(alpha.maxCoeff() == doctest::Approx(1.0));

	const MatrixXd P_K =
		eig_solver.eigenvectors() * alpha.asDiagonal() *
		eig_solver.eigenvectors().transpose();
	const MatrixXd expected_task_map =
		(MatrixXd::Identity(2, 2) - P_K) * J_stack;
	const MatrixXd actual_task_map =
		J_stack * handler.getStackedTasksNullspace().transpose();

	CHECK((actual_task_map - expected_task_map).norm() < kTol);
}

TEST_CASE("MultiTaskHandler retention gains are continuous through thresholds") {
	const double low = 0.8;
	const double high = 0.9;
	const double eps = 1e-6;

	CHECK(MultiTaskHandler::computeRetentionGain(low, low, high) ==
		  doctest::Approx(0.0));
	CHECK(MultiTaskHandler::computeRetentionGain(high, low, high) ==
		  doctest::Approx(1.0));
	CHECK(MultiTaskHandler::computeRetentionGain(0.5 * (low + high), low,
												 high) ==
		  doctest::Approx(0.5));

	const double near_low =
		MultiTaskHandler::computeRetentionGain(low + eps, low, high);
	const double nearer_low =
		MultiTaskHandler::computeRetentionGain(low + 2.0 * eps, low, high);
	const double near_high =
		MultiTaskHandler::computeRetentionGain(high - eps, low, high);
	const double nearer_high =
		MultiTaskHandler::computeRetentionGain(high - 2.0 * eps, low, high);

	CHECK(near_low > 0.0);
	CHECK(near_low < 1e-8);
	CHECK(nearer_low > near_low);
	CHECK(near_high < 1.0);
	CHECK(near_high > 1.0 - 1e-8);
	CHECK(nearer_high < near_high);

	double previous = 0.0;
	for (int i = 1; i < 100; ++i) {
		const double lambda = low + (high - low) * i / 100.0;
		const double alpha =
			MultiTaskHandler::computeRetentionGain(lambda, low, high);
		CHECK(alpha >= previous);
		previous = alpha;
	}
}

TEST_CASE("condition-number-bounded mass helper caps eigenvalue spread") {
	MatrixXd M = MatrixXd::Zero(3, 3);
	M.diagonal() << 1e-3, 1.0, 1e3;

	const double max_condition_number = 50.0;
	const MatrixXd M_bounded =
		SaiPrimitives::conditionNumberBoundedMatrix(M, max_condition_number);
	const MatrixXd M_inv_bounded =
		SaiPrimitives::conditionNumberBoundedInverse(M, max_condition_number);

	Eigen::SelfAdjointEigenSolver<MatrixXd> eig_solver(M_bounded);
	REQUIRE(eig_solver.info() == Eigen::Success);
	const VectorXd eig = eig_solver.eigenvalues();

	CHECK(eig.minCoeff() > 0.0);
	CHECK(eig.maxCoeff() / eig.minCoeff() <=
		  max_condition_number * (1.0 + 1e-9));
	CHECK((M_bounded * M_inv_bounded - MatrixXd::Identity(3, 3)).norm() <
		  1e-9);
}
