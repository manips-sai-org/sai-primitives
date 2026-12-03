/*
 * MotionForceTask.cpp
 *
 *      Author: Mikael Jorda
 */

#include "MotionForceTask.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

using namespace std;
using namespace Eigen;

namespace SaiPrimitives {

namespace {

void resetIntegratedErrorOnZeroCrossing(
	const Vector3d& previous_error,
	const Vector3d& current_error,
	Vector3d& integrated_error) {
	for (int i = 0; i < 3; ++i) {
		if (previous_error(i) * current_error(i) < 0.0) {
			integrated_error(i) = 0.0;
		}
	}
}

}  // namespace

MotionForceTask::MotionForceTask(
	std::shared_ptr<SaiModel::SaiModel>& robot, const string& link_name,
	const Affine3d& compliant_frame, const std::string& task_name,
	const bool is_force_motion_parametrization_in_compliant_frame,
	const double loop_timestep)
	: TemplateTask(robot, task_name, TaskType::MOTION_FORCE_TASK,
				   loop_timestep) {
	_link_name = link_name;
	_compliant_frame = compliant_frame;
	_is_force_motion_parametrization_in_compliant_frame =
		is_force_motion_parametrization_in_compliant_frame;

	_partial_task_projection = Matrix<double, 6, 6>::Identity(6, 6);

	initialSetup();
}

MotionForceTask::MotionForceTask(
	std::shared_ptr<SaiModel::SaiModel>& robot, const string& link_name,
	std::vector<Vector3d> controlled_directions_translation,
	std::vector<Vector3d> controlled_directions_rotation,
	const Affine3d& compliant_frame, const std::string& task_name,
	const bool is_force_motion_parametrization_in_compliant_frame,
	const double loop_timestep)
	: TemplateTask(robot, task_name, TaskType::MOTION_FORCE_TASK,
				   loop_timestep) {
	_link_name = link_name;
	_compliant_frame = compliant_frame;
	_is_force_motion_parametrization_in_compliant_frame =
		is_force_motion_parametrization_in_compliant_frame;

	if (controlled_directions_translation.empty() &&
		controlled_directions_rotation.empty()) {
		throw invalid_argument(
			"controlled_directions_translation and "
			"controlled_directions_rotation cannot both be empty in "
			"MotionForceTask::MotionForceTask\n");
	}

	MatrixXd controlled_translation_range_basis = MatrixXd::Zero(3, 1);
	MatrixXd controlled_rotation_range_basis = MatrixXd::Zero(3, 1);

	if (controlled_directions_translation.size() != 0) {
		MatrixXd controlled_translation_vectors =
			MatrixXd::Zero(3, controlled_directions_translation.size());
		for (int i = 0; i < controlled_directions_translation.size(); i++) {
			controlled_translation_vectors.col(i) =
				controlled_directions_translation[i];
		}
		controlled_translation_range_basis =
			SaiModel::matrixRangeBasis(controlled_translation_vectors);
	}

	if (controlled_directions_rotation.size() != 0) {
		MatrixXd controlled_rotation_vectors =
			MatrixXd::Zero(3, controlled_directions_rotation.size());
		for (int i = 0; i < controlled_directions_rotation.size(); i++) {
			controlled_rotation_vectors.col(i) =
				controlled_directions_rotation[i];
		}

		controlled_rotation_range_basis =
			SaiModel::matrixRangeBasis(controlled_rotation_vectors);
	}

	_partial_task_projection.setZero();
	_partial_task_projection.block<3, 3>(0, 0) =
		controlled_translation_range_basis *
		controlled_translation_range_basis.transpose();
	_partial_task_projection.block<3, 3>(3, 3) =
		controlled_rotation_range_basis *
		controlled_rotation_range_basis.transpose();

	initialSetup();
}

void MotionForceTask::initialSetup() {
	int dof = getConstRobotModel()->dof();
	_T_control_to_sensor = Affine3d::Identity();

	// POPC force
	_POPC_force.reset(new POPCExplicitForceControl(getLoopTimestep()));
	disablePassivity();  // stylistic choice

	// enable zero-crossing reset
	enableZeroForceCrossing();
	enableZeroMomentCrossing();
	enableZeroPositionCrossing();
	enableZeroOrientationCrossing();

	// motion
	_current_position = getConstRobotModel()->positionInWorld(
		_link_name, _compliant_frame.translation());
	_current_orientation = getConstRobotModel()->rotationInWorld(
		_link_name, _compliant_frame.rotation());

	// default values for gains and velocity saturation
	setPosControlGains(DefaultParameters::kp_pos, DefaultParameters::kv_pos,
					   DefaultParameters::ki_pos);
	setOriControlGains(DefaultParameters::kp_ori, DefaultParameters::kv_ori,
					   DefaultParameters::ki_ori);
	setForceControlGains(DefaultParameters::kp_force,
						 DefaultParameters::kv_force,
						 DefaultParameters::ki_force);
	setMomentControlGains(DefaultParameters::kp_moment,
						  DefaultParameters::kv_moment,
						  DefaultParameters::ki_moment);

	if (DefaultParameters::use_velocity_saturation) {
		enableVelocitySaturation(
			DefaultParameters::linear_saturation_velocity,
			DefaultParameters::angular_saturation_velocity);
	} else {
		disableVelocitySaturation();
	}

	_kff_force = DefaultParameters::kff_force;
	_kff_moment = DefaultParameters::kff_moment;
	_max_force_control_feedback_output =
		DefaultParameters::max_force_control_feedback_output;
	_max_moment_control_feedback_output =
		DefaultParameters::max_moment_control_feedback_output;

	_force_space_dimension = DefaultParameters::force_space_dimension;
	_moment_space_dimension = DefaultParameters::moment_space_dimension;
	setClosedLoopForceControl(DefaultParameters::closed_loop_force_control);
	setClosedLoopMomentControl(DefaultParameters::closed_loop_moment_control);

	// initialize matrices sizes
	_jacobian.setZero(6, dof);
	_projected_jacobian.setZero(6, dof);
	_Lambda.setZero(6, 6);
	_Lambda_modified.setZero(6, 6);
	_Jbar.setZero(dof, 6);
	_N.setZero(dof, dof);
	_N_prec = MatrixXd::Identity(dof, dof);

	MatrixXd range_pos =
		SaiModel::matrixRangeBasis(_partial_task_projection.block<3, 3>(0, 0));
	MatrixXd range_ori =
		SaiModel::matrixRangeBasis(_partial_task_projection.block<3, 3>(3, 3));

	_pos_range = range_pos.norm() == 0 ? 0 : range_pos.cols();
	_ori_range = range_ori.norm() == 0 ? 0 : range_ori.cols();

	if (_pos_range + _ori_range == 0)  // should not happen
	{
		throw invalid_argument(
			"controlled_directions_translation and "
			"controlled_directions_rotation cannot both be empty in "
			"MotionForceTask::MotionForceTask\n");
	}

	_current_task_range.setZero(6, _pos_range + _ori_range);
	if (_pos_range > 0) {
		_current_task_range.block(0, 0, 3, _pos_range) = range_pos;
	}
	if (_ori_range > 0) {
		_current_task_range.block(3, _pos_range, 3, _ori_range) = range_ori;
	}

	// trajectory generation
	_otg = make_unique<OTG_6dof_cartesian>(
		_current_position, _current_orientation, getLoopTimestep());
	if (DefaultParameters::use_internal_otg) {
		if (DefaultParameters::internal_otg_jerk_limited) {
			enableInternalOtgJerkLimited(
				DefaultParameters::otg_max_linear_velocity,
				DefaultParameters::otg_max_linear_acceleration,
				DefaultParameters::otg_max_linear_jerk,
				DefaultParameters::otg_max_angular_velocity,
				DefaultParameters::otg_max_angular_acceleration,
				DefaultParameters::otg_max_angular_jerk);
		} else {
			enableInternalOtgAccelerationLimited(
				DefaultParameters::otg_max_linear_velocity,
				DefaultParameters::otg_max_linear_acceleration,
				DefaultParameters::otg_max_angular_velocity,
				DefaultParameters::otg_max_angular_acceleration);
		}
	} else {
		disableInternalOtg();
	}
	_automatic_otg_tracking_switch_enabled = false;
	_automatic_otg_tracking_switch_active = false;
	_automatic_otg_tracking_switch_goal_initialized = false;
	_automatic_otg_tracking_streamed_goal_counter = 0;
	_automatic_otg_tracking_stable_goal_counter = 0;
	_automatic_otg_tracking_previous_goal_position = _current_position;
	_automatic_otg_tracking_previous_goal_orientation = _current_orientation;

	// get joint dependency and rank of task
	_joint_dependency = getConstRobotModel()->linkDependencyVector(_link_name);
	int task_rank = (_pos_range + _ori_range < _joint_dependency.size()) ? 
					(_pos_range + _ori_range) : _joint_dependency.size();

	// singularity handler
	_singularity_handler = std::make_unique<SingularityHandler>(getConstRobotModel(),
		      													_link_name,
																_compliant_frame,
																task_rank,
															    _joint_dependency,
															    getLoopTimestep(), 
															    false);
	enableSingularityHandling();
	setSingularityHandlingBound(DefaultParameters::singularity_bound);
	setDynamicDecouplingType(DefaultParameters::dynamic_decoupling_type);
	setBoundedInertiaEstimateThreshold(DefaultParameters::bie_threshold, SingularityHandler::DefaultParameters::singular_bie_threshold);
	
	_singularity_pos_exit_tol = DefaultParameters::singularity_pos_exit_tol;
	_singularity_ori_exit_tol = DefaultParameters::singularity_ori_exit_tol;
	_singularity_linear_vel_exit_tol = DefaultParameters::singularity_linear_vel_exit_tol;
	_singularity_angular_vel_exit_tol = DefaultParameters::singularity_angular_vel_exit_tol;
	_prev_velocity_saturation = false;
	_prev_is_in_singularity = false;
	_handle_singularity_exit = false;
	_singularity_exit_vel_check = true;
	_singularity_ramp_angular_acceleration = DefaultParameters::singularity_ramp_angular_acceleration;
	_singularity_ramp_linear_acceleration = DefaultParameters::singularity_ramp_linear_acceleration;
	_singularity_exit_linear_vel = DefaultParameters::linear_saturation_velocity;
	_singularity_exit_angular_vel = DefaultParameters::angular_saturation_velocity;

	_remove_floating_base_dependency = false;

	reInitializeTask();
}

void MotionForceTask::reInitializeTask() {
	int dof = getConstRobotModel()->dof();

	// motion
	_current_position = getConstRobotModel()->positionInWorld(
		_link_name, _compliant_frame.translation());
	_goal_position = _current_position;
	_desired_position = _current_position;
	_current_orientation = getConstRobotModel()->rotationInWorld(
		_link_name, _compliant_frame.rotation());
	_goal_orientation = _current_orientation;
	_desired_orientation = _current_orientation;

	_current_linear_velocity.setZero();
	_goal_linear_velocity.setZero();
	_desired_linear_velocity.setZero();
	_current_angular_velocity.setZero();
	_goal_angular_velocity.setZero();
	_desired_angular_velocity.setZero();
	_goal_linear_acceleration.setZero();
	_desired_linear_acceleration.setZero();
	_goal_angular_acceleration.setZero();
	_desired_angular_acceleration.setZero();

	_orientation_error.setZero();
	_integrated_position_error.setZero();
	_integrated_orientation_error.setZero();

	_goal_force.setZero();
	_sensed_force_control_world_frame.setZero();
	_sensed_force_sensor_frame.setZero();
	_goal_moment.setZero();
	_sensed_moment_control_world_frame.setZero();
	_sensed_moment_sensor_frame.setZero();

	resetIntegrators();
	_prev_force_error.setZero();
	_prev_moment_error.setZero();

	_task_force.setZero(6);
	_unit_mass_force.setZero(6);

	_otg->reInitialize(_current_position, _current_orientation);
	if (_automatic_otg_tracking_switch_active) {
		_otg->disableTrackingMode();
	}
	_automatic_otg_tracking_switch_active = false;
	_automatic_otg_tracking_switch_goal_initialized = false;
	_automatic_otg_tracking_streamed_goal_counter = 0;
	_automatic_otg_tracking_stable_goal_counter = 0;
}

void MotionForceTask::updateTaskModel(const MatrixXd& N_prec) {
	const auto robot = getConstRobotModel();
	const int robot_dof = robot->dof();
	if (N_prec.rows() != N_prec.cols()) {
		throw invalid_argument(
			"N_prec matrix not square in MotionForceTask::updateTaskModel\n");
	}
	if (N_prec.rows() != robot_dof) {
		throw invalid_argument(
			"N_prec matrix size not consistent with robot dof in "
			"MotionForceTask::updateTaskModel\n");
	}

	_N_prec = N_prec;

	MatrixXd J_task = robot->JWorldFrame(_link_name, _compliant_frame.translation());
	if (_remove_floating_base_dependency) {
		J_task.block(0, 0, J_task.rows(), 6).setZero();  
	}

	_jacobian = _partial_task_projection * J_task;
				
	_projected_jacobian = _jacobian * _N_prec;

	_singularity_handler->updateTaskModel(_projected_jacobian, _N_prec);
	_N = _singularity_handler->getNullspace();
}

VectorXd MotionForceTask::computeTorques(const Eigen::VectorXd& tau_prec) {
	const auto robot = getConstRobotModel();
	const MatrixXd& M_inv =
		_dynamic_decoupling_type == BOUNDED_CONDITION_NUMBER
			? robot->MRegInv()
			: robot->MInv();

	VectorXd task_torques = computeTorques();
	VectorXd disturbance_compensation = VectorXd::Zero(robot->dof());
	if (_singularity_handler->getSingularityStatus()) {
		VectorXd unit_disturbance_force = _jacobian * M_inv * tau_prec;
		const auto& non_singular_jacobian = _singularity_handler->getNonSingularJacobian();
		const auto& non_singular_lambda = _singularity_handler->getNonSingularLambda();
		if (!non_singular_jacobian.isZero()) {
			disturbance_compensation =
				non_singular_jacobian.transpose() * non_singular_lambda *
				unit_disturbance_force;
		}
		const auto& singular_joint_jacobian = _singularity_handler->getSingularJointSpaceJacobian();
		const auto& singular_joint_lambda = _singularity_handler->getSingularJointSpaceLambda();
		if (!singular_joint_jacobian.isZero()) {
			disturbance_compensation += 
				singular_joint_jacobian.transpose() * singular_joint_lambda *
				unit_disturbance_force;
		}
	} else {
		disturbance_compensation = _projected_jacobian.transpose() *
											_Lambda * _jacobian *
											M_inv * tau_prec;
	}
	return task_torques - disturbance_compensation;
}

VectorXd MotionForceTask::computeTorques() {
	const auto robot = getConstRobotModel();
	const int dof = robot->dof();
	VectorXd task_joint_torques = VectorXd::Zero(dof);
	_jacobian = _partial_task_projection *
				robot->JWorldFrame(_link_name, _compliant_frame.translation());
	_projected_jacobian = _jacobian * _N_prec;

	// update controller state
	_current_position =
		robot->positionInWorld(_link_name, _compliant_frame.translation());
	_current_orientation =
		robot->rotationInWorld(_link_name, _compliant_frame.rotation());

	_orientation_error =
		SaiModel::orientationError(_goal_orientation, _current_orientation);
	const VectorXd& dq = robot->dq();
	_current_linear_velocity = _jacobian.topRows(3) * dq;
	_current_angular_velocity = _jacobian.bottomRows(3) * dq;

	if (_pos_range + _ori_range == 0) {
		// there is no controllable degree of freedom for the task, just return
		// zero torques. should maybe print a warning here
		return task_joint_torques;
	}

	Matrix3d sigma_force = sigmaForce();
	Matrix3d sigma_moment = sigmaMoment();
	Matrix3d sigma_position = sigmaPosition();
	Matrix3d sigma_orientation = sigmaOrientation();

	Vector3d goal_force = getGoalForce();
	Vector3d goal_moment = getGoalMoment();

	Vector3d force_feedback_related_force = Vector3d::Zero();
	Vector3d position_related_force = Vector3d::Zero();
	Vector3d moment_feedback_related_force = Vector3d::Zero();
	Vector3d orientation_related_force = Vector3d::Zero();
	Vector3d force_damping_related_force = Vector3d::Zero();
	Vector3d moment_damping_related_force = Vector3d::Zero();

	// force related terms
	if (_closed_loop_force_control) {

		Vector3d curr_force_error = _sensed_force_control_world_frame - _goal_force;

		// handle zero-crossing reset
		if (_zero_force_crossing_flag) {
			resetIntegratedErrorOnZeroCrossing(
				_prev_force_error, curr_force_error, _integrated_force_error);
		}

		_prev_force_error = curr_force_error;

		// update the integrated error
		_integrated_force_error +=
			sigma_force * (_sensed_force_control_world_frame - goal_force) *
			getLoopTimestep();

		// compute the feedback term and saturate it
		Vector3d force_feedback_term =
			sigma_force *
			(-_kp_force * (_sensed_force_control_world_frame - goal_force) -
			 _ki_force * _integrated_force_error);
		if (force_feedback_term.norm() > _max_force_control_feedback_output) {
			force_feedback_term *=
				_max_force_control_feedback_output / force_feedback_term.norm();
		}

		// compute the final contribution
		if (_POPC_force->isEnabled()) {
			force_feedback_related_force =
				_POPC_force->computePassivitySaturatedForce(
					sigma_force * goal_force,
					sigma_force * _sensed_force_control_world_frame,
					sigma_force * force_feedback_term,
					sigma_force * _current_linear_velocity, _kv_force, _kff_force);
		} else {
			force_feedback_related_force = force_feedback_term;
			force_damping_related_force =
				sigma_force * (-_kv_force * _current_linear_velocity);
		}		
	} else	// open loop force control
	{
		force_damping_related_force =
			sigma_force * (-_kv_force * _current_linear_velocity);
	}

	// moment related terms
	if (_closed_loop_moment_control) {

		Vector3d curr_moment_error = _sensed_moment_control_world_frame - goal_moment;

		// handle zero-crossing reset
		if (_zero_moment_crossing_flag) {
			resetIntegratedErrorOnZeroCrossing(
				_prev_moment_error, curr_moment_error,
				_integrated_moment_error);
		}

		_prev_moment_error = curr_moment_error;

		// update the integrated error
		_integrated_moment_error +=
			sigma_moment * (_sensed_moment_control_world_frame - goal_moment) *
			getLoopTimestep();

		// compute the feedback term
		Vector3d moment_feedback_term =
			sigma_moment *
			(-_kp_moment * (_sensed_moment_control_world_frame - goal_moment) -
			 _ki_moment * _integrated_moment_error);

		// saturate the feedback term
		if (moment_feedback_term.norm() > _max_moment_control_feedback_output) {
			moment_feedback_term *= _max_moment_control_feedback_output /
									moment_feedback_term.norm();
		}

		// compute the final contribution
		moment_feedback_related_force =
			sigma_moment *
			(moment_feedback_term);

		moment_damping_related_force =
			sigma_moment * (-_kv_moment * _current_angular_velocity);

	} else	// open loop moment control
	{
		moment_damping_related_force =
			sigma_moment * (-_kv_moment * _current_angular_velocity);
	}

	// enable velocity saturation with ramping saturation velocity if exiting a singularity
	_is_in_singularity = _singularity_handler->getSingularityStatus() && _handle_singularity;
	
	if (_singularity_handler->getSingularityTransitionStatus() && 
			_handle_singularity && !_handle_singularity_exit) {

		_handle_singularity_exit = true;

		// Keep both initial limits positive, including recovery from rest.
		const double max_linear_velocity = std::max(
			_current_linear_velocity.norm() * DefaultParameters::singularity_exit_velocity_scaling,
			DefaultParameters::singularity_exit_min_linear_velocity);
		const double max_angular_velocity = std::max(
			_current_angular_velocity.norm() * DefaultParameters::singularity_exit_velocity_scaling,
			DefaultParameters::singularity_exit_min_angular_velocity);

		// enable velocity saturation if not enabled
		// if current velocity is different original velocity saturation value, then ramp up or down based on acceleration rates 
		// if previously unsaturated, start from the floored measured speeds
		if (!_use_velocity_saturation_flag) {

			enableVelocitySaturation(max_linear_velocity, max_angular_velocity);
			
			// set operating velocity targets if larger than exiting velocity
			if (max_linear_velocity < _singularity_exit_linear_vel) {
				_goal_interpolation_linear_velocity = _singularity_exit_linear_vel;
			} else {
				_goal_interpolation_linear_velocity = max_linear_velocity;
			}

			if (max_angular_velocity < _singularity_exit_angular_vel) {
				_goal_interpolation_angular_velocity = _singularity_exit_angular_vel;
			} else {
				_goal_interpolation_angular_velocity = max_angular_velocity;
			}
			
			// store previous saturation setting
			_prev_velocity_saturation = false;

		} else {

			// set operating velocity targets to default velocity 
			_prev_linear_saturation_velocity = _linear_saturation_velocity;
			_prev_angular_saturation_velocity = _angular_saturation_velocity;
			_goal_interpolation_linear_velocity = _prev_linear_saturation_velocity;
			_goal_interpolation_angular_velocity = _prev_angular_saturation_velocity;

			// start recovery from the floored measured speeds
			enableVelocitySaturation(max_linear_velocity, max_angular_velocity);
			
			// store previous saturation setting
			_prev_velocity_saturation = true;
		}

		_prev_is_in_singularity = _is_in_singularity;

	} else if (_handle_singularity_exit) {

		// handle exit from velocity saturation ramping
		bool exit_interpolation = false;

		if (!_is_in_singularity) {
			if (goalPositionReached(_singularity_pos_exit_tol) && goalOrientationReached(_singularity_ori_exit_tol)) {

				exit_interpolation = true;

				if (_singularity_exit_vel_check) {
					double linear_vel_error = _current_linear_velocity.norm();
					double angular_vel_error = _current_angular_velocity.norm();
					if (!_prev_velocity_saturation) {
						linear_vel_error = (_current_linear_velocity - _goal_linear_velocity).norm();
						angular_vel_error = (_current_angular_velocity - _goal_angular_velocity).norm();
					}

					if (linear_vel_error > _singularity_linear_vel_exit_tol || 
						angular_vel_error > _singularity_angular_vel_exit_tol) {
							exit_interpolation = false;
					}
				}

				if (exit_interpolation) {
					_handle_singularity_exit = false;
					if (_prev_velocity_saturation) {
						enableVelocitySaturation(_prev_linear_saturation_velocity, _prev_angular_saturation_velocity);
					} else {
						disableVelocitySaturation();
					}
				}

			}
		}
		
		if (!exit_interpolation) {
			// compute new saturation velocity from ramp rate
			const double dt = getLoopTimestep();
			{
				double delta = _goal_interpolation_linear_velocity - _linear_saturation_velocity;
				double max_step = _singularity_ramp_linear_acceleration * dt;
				_linear_saturation_velocity += std::clamp(delta, -max_step, max_step);
			}

			{
				double delta = _goal_interpolation_angular_velocity - _angular_saturation_velocity;
				double max_step = _singularity_ramp_angular_acceleration * dt;
				_angular_saturation_velocity += std::clamp(delta, -max_step, max_step);
			}
		}

	}

	// motion related terms
	// compute next state from trajectory generation
	_desired_position = _goal_position;
	_desired_orientation = _goal_orientation;
	_desired_linear_velocity = _goal_linear_velocity;
	_desired_angular_velocity = _goal_angular_velocity;
	_desired_linear_acceleration = _goal_linear_acceleration;
	_desired_angular_acceleration = _goal_angular_acceleration;

	if (_use_internal_otg_flag) {
		updateAutomaticInternalOtgTrackingModeSwitch();
		_otg->setGoalPositionLinearVelocityAndAcceleration(
			_goal_position, _goal_linear_velocity, _goal_linear_acceleration);
		_otg->setGoalOrientationAngularVelocityAndAcceleration(
			_goal_orientation, _goal_angular_velocity,
			_goal_angular_acceleration);
		_otg->update();

		_desired_position = _otg->getNextPosition();
		_desired_linear_velocity = _otg->getNextLinearVelocity();
		_desired_linear_acceleration = _otg->getNextLinearAcceleration();
		_desired_orientation = _otg->getNextOrientation();
		_desired_angular_velocity = _otg->getNextAngularVelocity();
		_desired_angular_acceleration = _otg->getNextAngularAcceleration();
	}

	// linear motion
	Vector3d curr_position_error =
		sigma_position * (_current_position - _desired_position);

	// handle zero-crossing reset
	if (_zero_position_crossing_flag) {
		resetIntegratedErrorOnZeroCrossing(
			_prev_position_error, curr_position_error,
			_integrated_position_error);
	}
	_prev_position_error = curr_position_error;

	// update integrated error for I term
	_integrated_position_error += curr_position_error * getLoopTimestep();

	// final contribution
	if (_use_velocity_saturation_flag) {
		const Matrix3d kv_pos_inv = SaiModel::computePseudoInverse(_kv_pos);
		// Automatic singularity-exit recovery limits the tracking correction.
		// Preserve the moving reference velocity (including an OTG sample) so
		// recovery does not replace trajectory tracking with a static-target servo.
		// Explicit velocity-saturation mode keeps its absolute velocity limit.
		const Vector3d tracking_velocity =
			_handle_singularity_exit && !_prev_velocity_saturation
				? _desired_linear_velocity : Vector3d::Zero();
		_desired_linear_velocity =
			-_kp_pos * kv_pos_inv * sigma_position *
				(_current_position - _desired_position) -
			_ki_pos * kv_pos_inv * _integrated_position_error;
		if (_desired_linear_velocity.norm() > _linear_saturation_velocity) {
			_desired_linear_velocity *=
				_linear_saturation_velocity / _desired_linear_velocity.norm();
		}
		_desired_linear_velocity += tracking_velocity;
		position_related_force =
			sigma_position *
			(_desired_linear_acceleration -
			 _kv_pos * (_current_linear_velocity - _desired_linear_velocity));
	} else {
		position_related_force =
			sigma_position *
			(_desired_linear_acceleration -
			 _kp_pos * (_current_position - _desired_position) -
			 _kv_pos * (_current_linear_velocity - _desired_linear_velocity) -
			 _ki_pos * _integrated_position_error);
	}

	// angular motion
	// orientation error
	Vector3d step_orientation_error =
		sigma_orientation *
		SaiModel::orientationError(_desired_orientation, _current_orientation);

	// handle zero-crossing reset
	if (_zero_orientation_crossing_flag) {
		resetIntegratedErrorOnZeroCrossing(
			_prev_orientation_error, step_orientation_error,
			_integrated_orientation_error);
	}
	_prev_orientation_error = step_orientation_error;

	// update integrated error for I term
	_integrated_orientation_error += step_orientation_error * getLoopTimestep();

	// final contribution
	if (_use_velocity_saturation_flag) {
		const Matrix3d kv_ori_inv = SaiModel::computePseudoInverse(_kv_ori);
		// Match linear recovery: limit the correction relative to the moving
		// reference. Explicit saturation still limits the combined command.
		const bool automatic_exit_recovery =
			_handle_singularity_exit && !_prev_velocity_saturation;
		const Vector3d tracking_velocity = automatic_exit_recovery
			? _desired_angular_velocity : Vector3d::Zero();
		const Vector3d angular_feedforward =
			!automatic_exit_recovery && _angular_velocity_feedforward_in_saturation_enabled
				? _desired_angular_velocity : Vector3d::Zero();
		_desired_angular_velocity =
			angular_feedforward - _kp_ori * kv_ori_inv * step_orientation_error -
			_ki_ori * kv_ori_inv * _integrated_orientation_error;
		if (_desired_angular_velocity.norm() > _angular_saturation_velocity) {
			_desired_angular_velocity *=
				_angular_saturation_velocity / _desired_angular_velocity.norm();
		}
		_desired_angular_velocity += tracking_velocity;
		orientation_related_force =
			sigma_orientation *
			(_desired_angular_acceleration -
			 _kv_ori * (_current_angular_velocity - _desired_angular_velocity));
	} else {
		orientation_related_force =
			sigma_orientation *
			(_desired_angular_acceleration - _kp_ori * step_orientation_error -
			 _kv_ori * (_current_angular_velocity - _desired_angular_velocity) -
			 _ki_ori * _integrated_orientation_error);
	}

	// compute task force
	Matrix<double, 6, 1> force_moment_contribution;
	Matrix<double, 6, 1> position_orientation_contribution;
	force_moment_contribution.head(3) = force_feedback_related_force;
	force_moment_contribution.tail(3) = moment_feedback_related_force;

	position_orientation_contribution.head(3) = position_related_force + force_damping_related_force;
	position_orientation_contribution.tail(3) = orientation_related_force + moment_damping_related_force;

	_unit_mass_force = position_orientation_contribution;

	Matrix<double, 6, 1> feedforward_force_moment =
		Matrix<double, 6, 1>::Zero();
	feedforward_force_moment.head(3) = sigma_force * goal_force;
	feedforward_force_moment.tail(3) = sigma_moment * goal_moment;

	if (_closed_loop_force_control) {
		feedforward_force_moment.head(3) *= _kff_force;
		feedforward_force_moment.tail(3) *= _kff_moment;
	}

	_linear_force_control =
		force_feedback_related_force + feedforward_force_moment.head(3);
	_linear_motion_control = position_related_force;

	// cout << "unit mass force :\n" << _unit_mass_force.transpose() << endl;
	// cout << "position_related_force :\n" <<
	// position_related_force.transpose() << endl; cout << "desired position
	// :\n" << _desired_position.transpose() << endl; cout << "current position
	// :\n" << _current_position.transpose() << endl; cout << "goal position
	// :\n" << _goal_position.transpose() << endl; cout << "sigma_position :\n"
	// << sigma_position << endl; cout << "force_moment_contribution :\n" <<
	// force_moment_contribution.transpose() << endl; cout <<
	// "feedforward_force_moment :\n" << feedforward_force_moment.transpose() <<
	// endl;

	// compute torque through singularity handler
	task_joint_torques = _singularity_handler->computeTorques(
		_unit_mass_force, force_moment_contribution + feedforward_force_moment);

	return task_joint_torques;
}

void MotionForceTask::enableInternalOtgAccelerationLimited(
	const double max_linear_velelocity, const double max_linear_acceleration,
	const double max_angular_velocity, const double max_angular_acceleration) {
	if (!_use_internal_otg_flag || _otg->getJerkLimitEnabled()) {
		_otg->reInitialize(_current_position, _current_orientation);
	}
	_otg->setMaxLinearVelocity(max_linear_velelocity);
	_otg->setMaxLinearAcceleration(max_linear_acceleration);
	_otg->setMaxAngularVelocity(max_angular_velocity);
	_otg->setMaxAngularAcceleration(max_angular_acceleration);
	_otg->disableJerkLimits();
	_use_internal_otg_flag = true;
}

void MotionForceTask::enableInternalOtgJerkLimited(
	const double max_linear_velelocity, const double max_linear_acceleration,
	const double max_linear_jerk, const double max_angular_velocity,
	const double max_angular_acceleration, const double max_angular_jerk) {
	if (!_use_internal_otg_flag || !_otg->getJerkLimitEnabled()) {
		_otg->reInitialize(_current_position, _current_orientation);
	}
	_otg->setMaxLinearVelocity(max_linear_velelocity);
	_otg->setMaxLinearAcceleration(max_linear_acceleration);
	_otg->setMaxAngularVelocity(max_angular_velocity);
	_otg->setMaxAngularAcceleration(max_angular_acceleration);
	_otg->setMaxJerk(max_linear_jerk, max_angular_jerk);
	_use_internal_otg_flag = true;
}

void MotionForceTask::enableAutomaticInternalOtgTrackingModeSwitch(
	const double max_streamed_goal_position_delta,
	const double max_streamed_goal_orientation_delta,
	const double goal_update_position_tolerance,
	const double goal_update_orientation_tolerance,
	const double stable_goal_duration,
	const size_t min_consecutive_streamed_goals,
	const double tracking_reactiveness,
	const size_t tracking_look_ahead_cycles,
	const size_t tracking_max_iterations,
	const TrackigMode tracking_mode) {
	if (max_streamed_goal_position_delta <= 0.0 ||
		max_streamed_goal_orientation_delta <= 0.0) {
		throw std::invalid_argument(
			"max streamed goal position and orientation deltas must be "
			"positive in "
			"MotionForceTask::enableAutomaticInternalOtgTrackingModeSwitch\n");
	}
	if (goal_update_position_tolerance < 0.0 ||
		goal_update_orientation_tolerance < 0.0 ||
		stable_goal_duration < 0.0) {
		throw std::invalid_argument(
			"goal update tolerances and stable goal duration must be positive "
			"or zero in "
			"MotionForceTask::enableAutomaticInternalOtgTrackingModeSwitch\n");
	}
	if (min_consecutive_streamed_goals == 0 ||
		tracking_look_ahead_cycles == 0 || tracking_max_iterations == 0) {
		throw std::invalid_argument(
			"min consecutive streamed goals, look-ahead cycles and max "
			"iterations must be positive in "
			"MotionForceTask::enableAutomaticInternalOtgTrackingModeSwitch\n");
	}
	if (tracking_reactiveness < 0.0 || tracking_reactiveness > 1.0) {
		throw std::invalid_argument(
			"tracking reactiveness must be in [0, 1] in "
			"MotionForceTask::enableAutomaticInternalOtgTrackingModeSwitch\n");
	}

	_automatic_otg_tracking_switch_params.max_streamed_goal_position_delta =
		max_streamed_goal_position_delta;
	_automatic_otg_tracking_switch_params.max_streamed_goal_orientation_delta =
		max_streamed_goal_orientation_delta;
	_automatic_otg_tracking_switch_params.goal_update_position_tolerance =
		goal_update_position_tolerance;
	_automatic_otg_tracking_switch_params.goal_update_orientation_tolerance =
		goal_update_orientation_tolerance;
	_automatic_otg_tracking_switch_params.stable_goal_duration =
		stable_goal_duration;
	_automatic_otg_tracking_switch_params.min_consecutive_streamed_goals =
		min_consecutive_streamed_goals;
	_automatic_otg_tracking_switch_params.tracking_reactiveness =
		tracking_reactiveness;
	_automatic_otg_tracking_switch_params.tracking_look_ahead_cycles =
		tracking_look_ahead_cycles;
	_automatic_otg_tracking_switch_params.tracking_max_iterations =
		tracking_max_iterations;
	_automatic_otg_tracking_switch_params.tracking_mode = tracking_mode;

	_automatic_otg_tracking_switch_enabled = true;
	_automatic_otg_tracking_switch_active = false;
	_automatic_otg_tracking_switch_goal_initialized = false;
	_automatic_otg_tracking_streamed_goal_counter = 0;
	_automatic_otg_tracking_stable_goal_counter = 0;
}

void MotionForceTask::disableAutomaticInternalOtgTrackingModeSwitch() {
	_automatic_otg_tracking_switch_enabled = false;
	if (_automatic_otg_tracking_switch_active) {
		_otg->disableTrackingMode();
	}
	_automatic_otg_tracking_switch_active = false;
	_automatic_otg_tracking_switch_goal_initialized = false;
	_automatic_otg_tracking_streamed_goal_counter = 0;
	_automatic_otg_tracking_stable_goal_counter = 0;
}

void MotionForceTask::updateAutomaticInternalOtgTrackingModeSwitch() {
	if (!_automatic_otg_tracking_switch_enabled) {
		return;
	}

	if (!_automatic_otg_tracking_switch_goal_initialized) {
		_automatic_otg_tracking_previous_goal_position = _goal_position;
		_automatic_otg_tracking_previous_goal_orientation = _goal_orientation;
		_automatic_otg_tracking_switch_goal_initialized = true;
		return;
	}

	const auto& params = _automatic_otg_tracking_switch_params;
	const double position_delta =
		(_goal_position - _automatic_otg_tracking_previous_goal_position)
			.norm();
	const double orientation_delta =
		SaiModel::orientationError(
			_goal_orientation,
			_automatic_otg_tracking_previous_goal_orientation).norm();
	const bool goal_changed =
		position_delta > params.goal_update_position_tolerance ||
		orientation_delta > params.goal_update_orientation_tolerance;
	const bool small_streamed_goal =
		position_delta <= params.max_streamed_goal_position_delta &&
		orientation_delta <= params.max_streamed_goal_orientation_delta;
	const size_t stable_cycles = static_cast<size_t>(std::ceil(
		params.stable_goal_duration /
		std::max(getLoopTimestep(), std::numeric_limits<double>::epsilon())));

	if (goal_changed) {
		_automatic_otg_tracking_stable_goal_counter = 0;
		_automatic_otg_tracking_previous_goal_position = _goal_position;
		_automatic_otg_tracking_previous_goal_orientation = _goal_orientation;

		if (small_streamed_goal) {
			++_automatic_otg_tracking_streamed_goal_counter;
		} else {
			_automatic_otg_tracking_streamed_goal_counter = 0;
			if (_automatic_otg_tracking_switch_active) {
				_otg->disableTrackingMode();
				_automatic_otg_tracking_switch_active = false;
			}
			return;
		}
	} else {
		_automatic_otg_tracking_streamed_goal_counter = 0;
		++_automatic_otg_tracking_stable_goal_counter;
		if (_automatic_otg_tracking_switch_active &&
			_automatic_otg_tracking_stable_goal_counter >= stable_cycles) {
			_otg->disableTrackingMode();
			_automatic_otg_tracking_switch_active = false;
		}
		return;
	}

	if (!_automatic_otg_tracking_switch_active &&
		_automatic_otg_tracking_streamed_goal_counter >=
			params.min_consecutive_streamed_goals) {
		_otg->enableTrackingMode(params.tracking_reactiveness,
								 params.tracking_look_ahead_cycles,
								 params.tracking_max_iterations,
								 params.tracking_mode);
		_automatic_otg_tracking_switch_active = true;
	}
}

Vector3d MotionForceTask::getPositionError() const {
	return sigmaPosition() * (_goal_position - _current_position);
}

Vector3d MotionForceTask::getOrientationError() const {
	return sigmaOrientation() * _orientation_error;
}

bool MotionForceTask::goalPositionReached(const double tolerance,
										  const bool verbose) {
	double position_error = (_goal_position - _current_position).transpose() *
							sigmaPosition() *
							(_goal_position - _current_position);
	position_error = sqrt(position_error);
	bool goal_reached = position_error < tolerance;
	if (verbose) {
		cout << "position error in MotionForceTask : " << position_error
			 << endl;
		cout << "Tolerance : " << tolerance << endl;
		cout << "Goal reached : " << goal_reached << endl << endl;
	}

	return goal_reached;
}

bool MotionForceTask::goalOrientationReached(const double tolerance,
											 const bool verbose) {
	double orientation_error = _orientation_error.transpose() *
							   sigmaOrientation() * _orientation_error;
	orientation_error = sqrt(orientation_error);
	bool goal_reached = orientation_error < tolerance;
	if (verbose) {
		cout << "orientation error in MotionForceTask : " << orientation_error
			 << endl;
		cout << "Tolerance : " << tolerance << endl;
		cout << "Goal reached : " << goal_reached << endl << endl;
	}

	return goal_reached;
}

void MotionForceTask::setPosControlGains(double kp_pos, double kv_pos,
										 double ki_pos) {
	if (kp_pos < 0 || kv_pos < 0 || ki_pos < 0) {
		throw invalid_argument(
			"all gains should be positive or zero in "
			"MotionForceTask::setPosControlGains\n");
	}
	// TODO: print warning if kv_pos is too small
	// if (kv_pos < 1e-2 && _use_velocity_saturation_flag) {
	// 	throw invalid_argument(
	// 		"cannot have kv_pos = 0 if using velocity saturation in "
	// 		"MotionForceTask::setPosControlGains\n");
	// }
	_are_pos_gains_isotropic = true;
	_kp_pos = kp_pos * Matrix3d::Identity();
	_kv_pos = kv_pos * Matrix3d::Identity();
	_ki_pos = ki_pos * Matrix3d::Identity();
}

void MotionForceTask::setPosControlGains(const VectorXd& kp_pos,
										 const VectorXd& kv_pos,
										 const VectorXd& ki_pos) {
	if (kp_pos.size() == 1 && kv_pos.size() == 1 && ki_pos.size() == 1) {
		setPosControlGains(kp_pos(0), kv_pos(0), ki_pos(0));
		return;
	}
	if (kp_pos.size() != 3 || kv_pos.size() != 3 || ki_pos.size() != 3) {
		throw invalid_argument(
			"kp_pos, kv_pos and ki_pos should be of size 1 or 3 in "
			"MotionForceTask::setPosControlGains\n");
	}
	if (kp_pos.minCoeff() < 0 || kv_pos.minCoeff() < 0 ||
		ki_pos.minCoeff() < 0) {
		throw invalid_argument(
			"all gains should be positive or zero in "
			"MotionForceTask::setPosControlGains\n");
	}
	// TODO: print warning if kv_pos is too small
	// if (kv_pos.minCoeff() < 1e-2 && _use_velocity_saturation_flag) {
	// 	throw invalid_argument(
	// 		"cannot have kv_pos = 0 if using velocity saturation in "
	// 		"MotionForceTask::setPosControlGains\n");
	// }
	_are_pos_gains_isotropic = false;
	_kp_pos = kp_pos.asDiagonal();
	_kv_pos = kv_pos.asDiagonal();
	_ki_pos = ki_pos.asDiagonal();
}

void MotionForceTask::setPosControlGainsUnsafe(const VectorXd& kp_pos,
											   const VectorXd& kv_pos,
											   const VectorXd& ki_pos) {
	if (kp_pos.size() == 1 && kv_pos.size() == 1 && ki_pos.size() == 1) {
		_are_pos_gains_isotropic = true;
		_kp_pos = kp_pos(0) * Matrix3d::Identity();
		_kv_pos = kv_pos(0) * Matrix3d::Identity();
		_ki_pos = ki_pos(0) * Matrix3d::Identity();
		return;
	}
	if (kp_pos.size() != 3 || kv_pos.size() != 3 || ki_pos.size() != 3) {
		throw invalid_argument(
			"kp_pos, kv_pos and ki_pos should be of size 1 or 3 in "
			"MotionForceTask::setPosControlGainsUnsafe\n");
	}
	_are_pos_gains_isotropic = false;
	_kp_pos = kp_pos.asDiagonal();
	_kv_pos = kv_pos.asDiagonal();
	_ki_pos = ki_pos.asDiagonal();
}

vector<PIDGains> MotionForceTask::getPosControlGains() const {
	if (_are_pos_gains_isotropic) {
		return vector<PIDGains>(
			1, PIDGains(_kp_pos(0, 0), _kv_pos(0, 0), _ki_pos(0, 0)));
	}
	Vector3d aniso_kp_robot_base = _kp_pos.diagonal();
	Vector3d aniso_kv_robot_base = _kv_pos.diagonal();
	Vector3d aniso_ki_robot_base = _ki_pos.diagonal();
	return vector<PIDGains>{
		PIDGains(aniso_kp_robot_base(0), aniso_kv_robot_base(0),
				 aniso_ki_robot_base(0)),
		PIDGains(aniso_kp_robot_base(1), aniso_kv_robot_base(1),
				 aniso_ki_robot_base(1)),
		PIDGains(aniso_kp_robot_base(2), aniso_kv_robot_base(2),
				 aniso_ki_robot_base(2))};
}

void MotionForceTask::setOriControlGains(double kp_ori, double kv_ori,
										 double ki_ori) {
	if (kp_ori < 0 || kv_ori < 0 || ki_ori < 0) {
		throw invalid_argument(
			"all gains should be positive or zero in "
			"MotionForceTask::setOriControlGains\n");
	}
	// TODO: print warning if kv_ori is too small
	// if (kv_ori < 1e-2 && _use_velocity_saturation_flag) {
	// 	throw invalid_argument(
	// 		"cannot have kv_ori = 0 if using velocity saturation in "
	// 		"MotionForceTask::setOriControlGains\n");
	// }
	_are_ori_gains_isotropic = true;
	_kp_ori = kp_ori * Matrix3d::Identity();
	_kv_ori = kv_ori * Matrix3d::Identity();
	_ki_ori = ki_ori * Matrix3d::Identity();
}

void MotionForceTask::setOriControlGains(const VectorXd& kp_ori,
										 const VectorXd& kv_ori,
										 const VectorXd& ki_ori) {
	if (kp_ori.size() == 1 && kv_ori.size() == 1 && ki_ori.size() == 1) {
		setOriControlGains(kp_ori(0), kv_ori(0), ki_ori(0));
		return;
	}
	if (kp_ori.size() != 3 || kv_ori.size() != 3 || ki_ori.size() != 3) {
		throw invalid_argument(
			"kp_ori, kv_ori and ki_ori should be of size 1 or 3 in "
			"MotionForceTask::setOriControlGains\n");
	}
	if (kp_ori.minCoeff() < 0 || kv_ori.minCoeff() < 0 ||
		ki_ori.minCoeff() < 0) {
		throw invalid_argument(
			"all gains should be positive or zero in "
			"MotionForceTask::setOriControlGains\n");
	}
	// TODO: print warning if kv_ori is too small
	// if (kv_ori.minCoeff() < 1e-2 && _use_velocity_saturation_flag) {
	// 	throw invalid_argument(
	// 		"cannot have kv_ori = 0 if using velocity saturation in "
	// 		"MotionForceTask::setOriControlGains\n");
	// }
	_are_ori_gains_isotropic = false;
	_kp_ori = kp_ori.asDiagonal();
	_kv_ori = kv_ori.asDiagonal();
	_ki_ori = ki_ori.asDiagonal();
}

void MotionForceTask::setOriControlGainsUnsafe(const VectorXd& kp_ori,
											   const VectorXd& kv_ori,
											   const VectorXd& ki_ori) {
	if (kp_ori.size() == 1 && kv_ori.size() == 1 && ki_ori.size() == 1) {
		_are_ori_gains_isotropic = true;
		_kp_ori = kp_ori(0) * Matrix3d::Identity();
		_kv_ori = kv_ori(0) * Matrix3d::Identity();
		_ki_ori = ki_ori(0) * Matrix3d::Identity();
		return;
	}
	if (kp_ori.size() != 3 || kv_ori.size() != 3 || ki_ori.size() != 3) {
		throw invalid_argument(
			"kp_ori, kv_ori and ki_ori should be of size 1 or 3 in "
			"MotionForceTask::setOriControlGains\n");
	}
	_are_ori_gains_isotropic = false;
	_kp_ori = kp_ori.asDiagonal();
	_kv_ori = kv_ori.asDiagonal();
	_ki_ori = ki_ori.asDiagonal();
}

vector<PIDGains> MotionForceTask::getOriControlGains() const {
	if (_are_ori_gains_isotropic) {
		return vector<PIDGains>(
			1, PIDGains(_kp_ori(0, 0), _kv_ori(0, 0), _ki_ori(0, 0)));
	}
	Vector3d aniso_kp_robot_base = _kp_ori.diagonal();
	Vector3d aniso_kv_robot_base = _kv_ori.diagonal();
	Vector3d aniso_ki_robot_base = _ki_ori.diagonal();
	return vector<PIDGains>{
		PIDGains(aniso_kp_robot_base(0), aniso_kv_robot_base(0),
				 aniso_ki_robot_base(0)),
		PIDGains(aniso_kp_robot_base(1), aniso_kv_robot_base(1),
				 aniso_ki_robot_base(1)),
		PIDGains(aniso_kp_robot_base(2), aniso_kv_robot_base(2),
				 aniso_ki_robot_base(2))};
}

Vector3d MotionForceTask::getGoalForce() const {
	Matrix3d rotation = _is_force_motion_parametrization_in_compliant_frame
							? getConstRobotModel()->rotationInWorld(
								  _link_name, _compliant_frame.rotation())
							: Matrix3d::Identity();
	return rotation * _goal_force;
}

Vector3d MotionForceTask::getGoalMoment() const {
	Matrix3d rotation = _is_force_motion_parametrization_in_compliant_frame
							? getConstRobotModel()->rotationInWorld(
								  _link_name, _compliant_frame.rotation())
							: Matrix3d::Identity();
	return rotation * _goal_moment;
}

void MotionForceTask::setSingularityExitRampAcceleration(
	const double linear_acceleration, const double angular_acceleration) {
	if (!std::isfinite(linear_acceleration) || linear_acceleration <= 0.0 ||
		!std::isfinite(angular_acceleration) || angular_acceleration <= 0.0) {
		throw invalid_argument(
			"MotionForceTask::setSingularityExitRampAcceleration: "
			"linear and angular accelerations must be finite and strictly positive");
	}
	_singularity_ramp_linear_acceleration = linear_acceleration;
	_singularity_ramp_angular_acceleration = angular_acceleration;
}

void MotionForceTask::enableVelocitySaturation(const double linear_vel_sat,
											   const double angular_vel_sat) {
	if (linear_vel_sat <= 0 || angular_vel_sat <= 0) {
		throw invalid_argument(
			"Velocity saturation values should be strictly positive or zero in "
			"MotionForceTask::enableVelocitySaturation\n");
	}
	// TODO: print warning if kv_pos or kv_ori is too small
	// if (_kv_pos.determinant() < 1e-3) {
	// 	throw invalid_argument(
	// 		"Cannot enable velocity saturation if kv_pos is singular in "
	// 		"MotionForceTask::enableVelocitySaturation\n");
	// }
	// if (_kv_ori.determinant() < 1e-3) {
	// 	throw invalid_argument(
	// 		"Cannot enable velocity saturation if kv_ori is singular in "
	// 		"MotionForceTask::enableVelocitySaturation\n");
	// }
	_use_velocity_saturation_flag = true;
	_linear_saturation_velocity = linear_vel_sat;
	_angular_saturation_velocity = angular_vel_sat;
}

void MotionForceTask::setForceSensorFrame(
	const string link_name, const Affine3d transformation_in_link) {
	if (link_name != _link_name) {
		throw invalid_argument(
			"The link to which is attached the sensor should be the same as "
			"the link to which is attached the control frame in "
			"MotionForceTask::setForceSensorFrame\n");
	}
	_T_control_to_sensor = _compliant_frame.inverse() * transformation_in_link;
}

void MotionForceTask::updateSensedForceAndMoment(
	const Vector3d sensed_force_sensor_frame,
	const Vector3d sensed_moment_sensor_frame) {
	_sensed_force_sensor_frame = sensed_force_sensor_frame;
	_sensed_moment_sensor_frame = sensed_moment_sensor_frame;

	// find the transform from base frame to control frame
	Affine3d T_world_link = getConstRobotModel()->transformInWorld(_link_name);
	Affine3d T_world_compliant_frame = T_world_link * _compliant_frame;

	// find the resolved sensed force and moment in control frame
	_sensed_force_control_world_frame =
		_T_control_to_sensor.rotation() * sensed_force_sensor_frame;
	_sensed_moment_control_world_frame =
		_T_control_to_sensor.translation().cross(
			_sensed_force_control_world_frame) +
		_T_control_to_sensor.rotation() * sensed_moment_sensor_frame;

	// rotate the quantities in base frame
	_sensed_force_control_world_frame =
		T_world_compliant_frame.rotation() * _sensed_force_control_world_frame;
	_sensed_moment_control_world_frame =
		T_world_compliant_frame.rotation() * _sensed_moment_control_world_frame;
}

bool MotionForceTask::parametrizeForceMotionSpaces(
	const int force_space_dimension,
	const Vector3d& force_or_motion_single_axis) {
	if (force_space_dimension < 0 || force_space_dimension > 3) {
		throw invalid_argument(
			"Force space dimension should be between 0 and 3 in "
			"MotionForceTask::parametrizeForceMotionSpaces\n");
	}
	bool reset = force_space_dimension != _force_space_dimension;
	_force_space_dimension = force_space_dimension;
	if (force_space_dimension == 1 || force_space_dimension == 2) {
		if (force_or_motion_single_axis.norm() < 1e-2) {
			throw invalid_argument(
				"Force or motion axis should be a non singular vector in "
				"MotionForceTask::parametrizeForceMotionSpaces\n");
		}
		reset = reset || !force_or_motion_single_axis.normalized().isApprox(
							 _force_or_motion_axis);
		_force_or_motion_axis = force_or_motion_single_axis.normalized();
	}
	if (reset) {
		_goal_position = _current_position;
		_goal_linear_velocity.setZero();
		_goal_linear_acceleration.setZero();
		_otg->reInitializeLinear(_current_position);
		resetIntegratorsLinear();
	}
	return reset;
}

bool MotionForceTask::parametrizeMomentRotMotionSpaces(
	const int moment_space_dimension,
	const Vector3d& moment_or_rot_motion_single_axis) {
	if (moment_space_dimension < 0 || moment_space_dimension > 3) {
		throw invalid_argument(
			"Moment space dimension should be between 0 and 3 in "
			"MotionForceTask::parametrizeMomentRotMotionSpaces\n");
	}
	bool reset = moment_space_dimension != _moment_space_dimension;
	_moment_space_dimension = moment_space_dimension;
	if (moment_space_dimension == 1 || moment_space_dimension == 2) {
		if (moment_or_rot_motion_single_axis.norm() < 1e-2) {
			throw invalid_argument(
				"Moment or rot motion axis should be a non singular vector in "
				"MotionForceTask::parametrizeMomentRotMotionSpaces\n");
		}
		reset =
			reset || !moment_or_rot_motion_single_axis.normalized().isApprox(
						 _moment_or_rotmotion_axis);
		_moment_or_rotmotion_axis =
			moment_or_rot_motion_single_axis.normalized();
	}
	if (reset) {
		_goal_orientation = _current_orientation;
		_goal_angular_velocity.setZero();
		_goal_angular_acceleration.setZero();
		_otg->reInitializeAngular(_current_orientation);
		resetIntegratorsAngular();
	}
	return reset;
}

Matrix3d MotionForceTask::sigmaForce() const {
	Matrix3d rotation = _is_force_motion_parametrization_in_compliant_frame
							? getConstRobotModel()->rotationInWorld(
								  _link_name, _compliant_frame.rotation())
							: Matrix3d::Identity();
	switch (_force_space_dimension) {
		case 0:
			return Matrix3d::Zero();
			break;
		case 1:
			return posSelectionProjector() * rotation * _force_or_motion_axis *
				   _force_or_motion_axis.transpose() * rotation.transpose() *
				   posSelectionProjector().transpose();
			break;
		case 2:
			return posSelectionProjector() *
				   (Matrix3d::Identity() -
					rotation * _force_or_motion_axis *
						_force_or_motion_axis.transpose() *
						rotation.transpose()) *
				   posSelectionProjector().transpose();
			break;
		case 3:
			return posSelectionProjector();
			break;

		default:
			// should never happen
			throw invalid_argument(
				"Force space dimension should be between 0 and 3 in "
				"MotionForceTask::sigmaForce\n");
			break;
	}
}

Matrix3d MotionForceTask::sigmaPosition() const {
	return posSelectionProjector() * (Matrix3d::Identity() - sigmaForce()) *
		   posSelectionProjector().transpose();
}

Matrix3d MotionForceTask::sigmaMoment() const {
	Matrix3d rotation = _is_force_motion_parametrization_in_compliant_frame
							? getConstRobotModel()->rotationInWorld(
								  _link_name, _compliant_frame.rotation())
							: Matrix3d::Identity();
	switch (_moment_space_dimension) {
		case 0:
			return Matrix3d::Zero();
			break;
		case 1:
			return oriSelectionProjector() * rotation *
				   _moment_or_rotmotion_axis *
				   _moment_or_rotmotion_axis.transpose() *
				   rotation.transpose() * oriSelectionProjector().transpose();
			break;
		case 2:
			return oriSelectionProjector() *
				   (Matrix3d::Identity() -
					rotation * _moment_or_rotmotion_axis *
						_moment_or_rotmotion_axis.transpose() *
						rotation.transpose()) *
				   oriSelectionProjector().transpose();
			break;
		case 3:
			return oriSelectionProjector();
			break;

		default:
			// should never happen
			throw invalid_argument(
				"Moment space dimension should be between 0 and 3 in "
				"MotionForceTask::sigmaMoment\n");
			break;
	}
}

Matrix3d MotionForceTask::sigmaOrientation() const {
	return oriSelectionProjector() * (Matrix3d::Identity() - sigmaMoment()) *
		   oriSelectionProjector().transpose();
}

void MotionForceTask::setClosedLoopForceControl(
	const bool closed_loop_force_control) {
	if (_closed_loop_force_control != closed_loop_force_control) {
		_closed_loop_force_control = closed_loop_force_control;
		resetIntegratorsLinear();
	}
}
void MotionForceTask::setClosedLoopMomentControl(
	const bool closed_loop_moment_control) {
	if (_closed_loop_moment_control != closed_loop_moment_control) {
		_closed_loop_moment_control = closed_loop_moment_control;
		resetIntegratorsAngular();
	}
}

void MotionForceTask::resetIntegrators() {
	resetIntegratorsLinear();
	resetIntegratorsAngular();
}

void MotionForceTask::resetIntegratorsLinear() {
	_integrated_position_error.setZero();
	_integrated_force_error.setZero();
	_prev_position_error.setZero();
}

void MotionForceTask::resetIntegratorsAngular() {
	_integrated_orientation_error.setZero();
	_integrated_moment_error.setZero();
	_prev_orientation_error.setZero();
}

} /* namespace SaiPrimitives */
