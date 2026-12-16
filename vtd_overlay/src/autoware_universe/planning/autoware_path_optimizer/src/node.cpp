// Copyright 2023 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <selfcar/trajectory_safety/surveyed_rail.hpp>
#include "autoware/path_optimizer/node.hpp"

#include "autoware/interpolation/spline_interpolation_points_2d.hpp"
#include "autoware/motion_utils/marker/marker_helper.hpp"
#include "autoware/motion_utils/trajectory/conversion.hpp"
#include "autoware/path_optimizer/debug_marker.hpp"
#include "autoware/path_optimizer/utils/geometry_utils.hpp"
#include "autoware/path_optimizer/utils/trajectory_utils.hpp"
#include "rclcpp/time.hpp"

#include <chrono>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::path_optimizer
{
namespace
{
template <class T>
std::vector<T> concatVectors(const std::vector<T> & prev_vector, const std::vector<T> & next_vector)
{
  std::vector<T> concatenated_vector;
  concatenated_vector.insert(concatenated_vector.end(), prev_vector.begin(), prev_vector.end());
  concatenated_vector.insert(concatenated_vector.end(), next_vector.begin(), next_vector.end());
  return concatenated_vector;
}

[[maybe_unused]] StringStamped createStringStamped(
  const rclcpp::Time & now, const std::string & data)
{
  StringStamped msg;
  msg.stamp = now;
  msg.data = data;
  return msg;
}

[[maybe_unused]] Float64Stamped createFloat64Stamped(const rclcpp::Time & now, const float & data)
{
  Float64Stamped msg;
  msg.stamp = now;
  msg.data = data;
  return msg;
}

void setZeroVelocityAfterStopPoint(std::vector<TrajectoryPoint> & traj_points)
{
  const auto opt_zero_vel_idx = autoware::motion_utils::searchZeroVelocityIndex(traj_points);
  if (opt_zero_vel_idx) {
    for (size_t i = opt_zero_vel_idx.value(); i < traj_points.size(); ++i) {
      traj_points.at(i).longitudinal_velocity_mps = 0.0;
    }
  }
}

constexpr double solver_failure_timeout_s = 3.0;

void limitSpeedDuringSolverFailure(
  std::vector<TrajectoryPoint> & points, const double elapsed_s, const double deceleration)
{
  if (elapsed_s <= 0.0 || deceleration <= 0.0) return;
  // Reserve one 10 Hz plan update before the existing timeout forces a stop.
  constexpr double plan_update_s = 0.1;
  const double limit = deceleration * std::max(0.0, solver_failure_timeout_s - elapsed_s - plan_update_s);
  for (auto & point : points) {
    point.longitudinal_velocity_mps = std::clamp(
      static_cast<double>(point.longitudinal_velocity_mps), -limit, limit);
  }
}

bool hasZeroVelocity(const TrajectoryPoint & traj_point)
{
  constexpr double zero_vel = 0.0001;
  return std::abs(traj_point.longitudinal_velocity_mps) < zero_vel;
}

std::vector<double> calcSegmentLengthVector(const std::vector<TrajectoryPoint> & points)
{
  std::vector<double> segment_length_vector;
  for (size_t i = 0; i < points.size() - 1; ++i) {
    const double segment_length = autoware_utils::calc_distance2d(points.at(i), points.at(i + 1));
    segment_length_vector.push_back(segment_length);
  }
  return segment_length_vector;
}
}  // namespace

PathOptimizer::PathOptimizer(const rclcpp::NodeOptions & node_options)
: Node("path_optimizer", node_options),
  vehicle_info_(autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo()),
  debug_data_ptr_(std::make_shared<DebugData>()),
  conditional_timer_(std::make_shared<ConditionalTimer>())
{
  // interface publisher
  traj_pub_ = create_publisher<Trajectory>("~/output/path", 1);
  virtual_wall_pub_ = create_publisher<MarkerArray>("~/virtual_wall", 1);
  boundary_stop_pub_ = create_publisher<autoware_internal_planning_msgs::msg::PlanningFactorArray>(
    "/planning/planning_factors/path_optimizer", rclcpp::QoS(1).reliable());

  // interface subscriber
  path_sub_ = create_subscription<Path>(
    "~/input/path", 1, std::bind(&PathOptimizer::onPath, this, std::placeholders::_1));
  boundary_reset_sub_ = create_subscription<Header>(
    "/planning/path_optimizer/reset_previous", rclcpp::QoS(1).reliable(),
    [this](const Header::ConstSharedPtr message) { boundary_reset_request_ = *message; });

  // debug publisher
  debug_extended_traj_pub_ = create_publisher<Trajectory>("~/debug/extended_traj", 1);
  debug_markers_pub_ = create_publisher<MarkerArray>("~/debug/marker", 1);
  debug_calculation_time_str_pub_ = create_publisher<StringStamped>("~/debug/calculation_time", 1);
  debug_calculation_time_float_pub_ =
    create_publisher<Float64Stamped>("~/debug/processing_time_ms", 1);
  debug_processing_time_detail_pub_ =
    create_publisher<autoware_utils::ProcessingTimeDetail>("~/debug/processing_time_detail_ms", 1);

  {  // parameters
    // parameter for option
    enable_outside_drivable_area_stop_ =
      declare_parameter<bool>("option.enable_outside_drivable_area_stop");
    rcl_interfaces::msg::ParameterDescriptor braking_descriptor;
    braking_descriptor.read_only = true;
    braking_descriptor.description = "Deceleration in m/s^2 while a valid cached path awaits a fresh solve; zero disables the speed cap";
    solver_failure_deceleration_ = declare_parameter<double>(
      "option.solver_failure_deceleration", 0.0, braking_descriptor);
    if (!std::isfinite(solver_failure_deceleration_) || solver_failure_deceleration_ < 0.0) {
      throw std::invalid_argument("option.solver_failure_deceleration must be finite and nonnegative");
    }
    enable_skip_optimization_ = declare_parameter<bool>("option.enable_skip_optimization");
    enable_reset_prev_optimization_ =
      declare_parameter<bool>("option.enable_reset_prev_optimization");
    use_footprint_polygon_for_outside_drivable_area_check_ =
      declare_parameter<bool>("option.use_footprint_polygon_for_outside_drivable_area_check");
    spread_stopped_recovery_ = declare_parameter<bool>("option.spread_stopped_recovery", false);
    enable_drivable_area_recovery_ =
      declare_parameter<bool>("option.enable_drivable_area_recovery", false);

    // parameter for debug marker
    enable_pub_debug_marker_ = declare_parameter<bool>("option.debug.enable_pub_debug_marker");
    enable_pub_extra_debug_marker_ =
      declare_parameter<bool>("option.debug.enable_pub_extra_debug_marker");

    // parameter for debug info
    enable_debug_info_ = declare_parameter<bool>("option.debug.enable_debug_info");

    vehicle_stop_margin_outside_drivable_area_ =
      declare_parameter<double>("common.vehicle_stop_margin_outside_drivable_area");

    // parameters for ego nearest search
    ego_nearest_param_ = EgoNearestParam(this);

    // parameters for trajectory
    traj_param_ = TrajectoryParam(this);

    // Diagnostics
    {
      updater_.setHardwareID("path_optimizer");
      updater_.add(
        "path_optimizer_emergency_stop", this, &PathOptimizer::onCheckPathOptimizationValid);
    }
  }

  time_keeper_ = std::make_shared<autoware_utils::TimeKeeper>(debug_processing_time_detail_pub_);

  // create core algorithm pointers with parameter declaration
  replan_checker_ptr_ = std::make_shared<ReplanChecker>(this, ego_nearest_param_);
  mpt_optimizer_ptr_ = std::make_shared<MPTOptimizer>(
    this, enable_debug_info_, ego_nearest_param_, vehicle_info_, traj_param_, debug_data_ptr_,
    time_keeper_);

  // reset planners
  // NOTE: This function must be called after core algorithms (e.g. mpt_optimizer_) have been
  // initialized.
  initializePlanning();

  // set parameter callback
  // NOTE: This function must be called after core algorithms (e.g. mpt_optimizer_) have been
  // initialized.
  set_param_res_ = this->add_on_set_parameters_callback(
    std::bind(&PathOptimizer::onParam, this, std::placeholders::_1));

  logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);
  published_time_publisher_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
}

rcl_interfaces::msg::SetParametersResult PathOptimizer::onParam(
  const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;

  // ROS floating-point descriptors allow an approximate boundary comparison;
  // OSQP requires a strict open interval. Reject before changing any state.
  for (const auto & parameter : parameters) {
    if (parameter.get_name() != "mpt.solver.relaxation_alpha") continue;
    const double alpha = parameter.as_double();
    if (!std::isfinite(alpha) || alpha <= 0.0 || alpha >= 2.0) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      result.reason = "mpt.solver.relaxation_alpha must be finite and strictly between 0 and 2";
      return result;
    }
  }

  // parameters for option
  update_param<bool>(
    parameters, "option.enable_outside_drivable_area_stop", enable_outside_drivable_area_stop_);
  update_param<bool>(parameters, "option.enable_skip_optimization", enable_skip_optimization_);
  update_param<bool>(parameters, "option.spread_stopped_recovery", spread_stopped_recovery_);
  update_param<bool>(
    parameters, "option.enable_drivable_area_recovery", enable_drivable_area_recovery_);
  update_param<bool>(
    parameters, "option.enable_reset_prev_optimization", enable_reset_prev_optimization_);
  update_param<bool>(
    parameters, "option.use_footprint_polygon_for_outside_drivable_area_check",
    use_footprint_polygon_for_outside_drivable_area_check_);

  // parameters for debug marker
  update_param<bool>(parameters, "option.debug.enable_pub_debug_marker", enable_pub_debug_marker_);
  update_param<bool>(
    parameters, "option.debug.enable_pub_extra_debug_marker", enable_pub_extra_debug_marker_);

  // parameters for debug info
  update_param<bool>(parameters, "option.debug.enable_debug_info", enable_debug_info_);

  update_param<double>(
    parameters, "common.vehicle_stop_margin_outside_drivable_area",
    vehicle_stop_margin_outside_drivable_area_);

  // parameters for ego nearest search
  ego_nearest_param_.onParam(parameters);

  // parameters for trajectory
  traj_param_.onParam(parameters);

  // parameters for core algorithms
  replan_checker_ptr_->onParam(parameters);
  mpt_optimizer_ptr_->onParam(parameters);

  // reset planners
  initializePlanning();

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";
  return result;
}

void PathOptimizer::initializePlanning()
{
  drivable_area_recovery_.reset();
  boundary_settled_stop_.reset();
  boundary_clearance_confirmation_.reset();
  boundary_confirmation_hold_pose_.reset();
  boundary_reset_request_.reset();
  stationary_recovery_reference_.reset();
  RCLCPP_DEBUG(get_logger(), "Initialize planning");

  mpt_optimizer_ptr_->initialize(enable_debug_info_, traj_param_);

  resetPreviousData();
}

void PathOptimizer::resetPreviousData()
{
  boundary_horizon_stop_pose_.reset();
  next_stopped_probe_ = 0;
  mpt_optimizer_ptr_->resetPreviousData();
}

void PathOptimizer::onPath(const Path::ConstSharedPtr path_ptr)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  stop_watch_.tic();

  // check if input path is valid
  if (!checkInputPath(*path_ptr, *get_clock())) {
    return;
  }

  // check if ego's odometry is valid
  const auto ego_odom_ptr = ego_odom_sub_.take_data();
  if (!ego_odom_ptr) {
    RCLCPP_INFO_SKIPFIRST_THROTTLE(
      get_logger(), *get_clock(), 5000, "Waiting for ego pose and twist.");
    return;
  }

  // 0. return if path is backward
  // TODO(murooka): support backward path
  const auto is_driving_forward = driving_direction_checker_.isDrivingForward(path_ptr->points);
  if (!is_driving_forward) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Backward path is NOT supported. Just converting path to trajectory");

    const auto traj_points = trajectory_utils::convertToTrajectoryPoints(path_ptr->points);
    const auto output_traj_msg =
      autoware::motion_utils::convertToTrajectory(traj_points, path_ptr->header);
    traj_pub_->publish(output_traj_msg);
    published_time_publisher_->publish_if_subscribed(traj_pub_, output_traj_msg.header.stamp);
    return;
  }

  // 1. create planner data
  const auto planner_data = createPlannerData(*path_ptr, ego_odom_ptr);

  // Include both the optimizer's state poses and the final published geometry
  // in one boundary-stop episode. A violation introduced by resampling must
  // receive the same single cold retry as a raw-state violation.
  const auto generate_full_trajectory = [&](const bool reset_previous) {
    const auto optimized_traj_points = generateOptimizedTrajectory(planner_data, reset_previous);
    auto full_traj_points = extendTrajectory(planner_data.traj_points, optimized_traj_points);

    // Resampling derives headings from the interpolated geometry. Those headings
    // can differ from the optimizer's state headings, changing a long vehicle's
    // swept footprint. Validate the actual published poses as well.
    const auto published_outside = findFirstOutsideDrivableArea(planner_data, full_traj_points);
    if (published_outside) {
      // The raw-state check may already have inserted an earlier stop. Keep its
      // feedback instead of overwriting it with a farther resampled violation;
      // otherwise diagnostics can claim the obstacle is far ahead while the
      // published trajectory correctly remains stopped near the vehicle.
      const auto raw_outside_pose = debug_data_ptr_->stop_pose_by_drivable_area;
      const bool published_is_earlier = !raw_outside_pose ||
        autoware::motion_utils::calcSignedArcLength(
          full_traj_points, full_traj_points.at(*published_outside).pose.position,
          raw_outside_pose->position) >= 0.0;
      if (published_is_earlier) {
        insertZeroVelocityOutsideDrivableArea(planner_data, full_traj_points, published_outside);
      }
    }
    return full_traj_points;
  };
  auto full_traj_points = generate_full_trajectory(false);
  const auto outside_pose = debug_data_ptr_->stop_pose_by_drivable_area;
  const bool near_stop = outside_pose && autoware::motion_utils::calcSignedArcLength(
    full_traj_points, planner_data.ego_pose.position, outside_pose->position) <= 2.0;
  const auto & twist = ego_odom_ptr->twist.twist;
  const bool settled = boundary_settled_stop_.update(
    now().seconds(), std::hypot(twist.linear.x, twist.linear.y), twist.angular.z);
  // Prolonged QP failure also publishes a stopped trajectory, but it need not
  // report a nearby boundary violation. Restricting a cold retry to near_stop
  // leaves that episode permanently anchored to its failed history even when
  // a fresh constrained solve from the measured stopped pose is feasible.
  // Moving vehicles retain continuity; a retry never bypasses any constraint
  // or either footprint check in generate_full_trajectory.
  const bool optimization_failure = is_optimization_failed_;
  const bool recovery_needed = near_stop || optimization_failure;
  const bool eligible = enable_drivable_area_recovery_ && enable_outside_drivable_area_stop_ &&
    !enable_skip_optimization_ && std::isfinite(planner_data.ego_vel) &&
    settled && recovery_needed;
  // A boundary violation far ahead is not the same stopped episode. Keeping
  // that far violation alone latched would consume the retry for a later corner.
  if (drivable_area_recovery_.update(now().seconds(), recovery_needed, eligible)) {
    full_traj_points = generate_full_trajectory(true);
    RCLCPP_WARN(
      get_logger(), "Cold optimization (%s): %s; all boundary checks retained",
      optimization_failure ? "optimization failure" : "boundary stop",
      is_optimization_failed_ ? "optimizer still failed" :
      debug_data_ptr_->stop_pose_by_drivable_area ? "still outside drivable area" : "passed");
  }

  if (boundary_horizon_stop_pose_) {
    // A newly solved stopping prefix remains a geometry stop until a valid
    // longer solution replaces it. Report the actual stop as well as any
    // farther violation, so observation cannot mistake it for a clear path.
    auto feedback = last_boundary_feedback_;
    feedback.header = planner_data.header;
    feedback.header.stamp = now();
    autoware_internal_planning_msgs::msg::PlanningFactor factor;
    factor.module = "path_optimizer";
    factor.behavior = autoware_internal_planning_msgs::msg::PlanningFactor::STOP;
    factor.detail = "validated_boundary_stop_horizon";
    factor.is_driving_forward = true;
    autoware_internal_planning_msgs::msg::ControlPoint point;
    point.pose = *boundary_horizon_stop_pose_;
    point.velocity = 0.0;
    point.distance = autoware::motion_utils::calcSignedArcLength(
      full_traj_points, planner_data.ego_pose.position, point.pose.position);
    factor.control_points.push_back(point);
    feedback.factors.push_back(factor);
    last_boundary_feedback_ = feedback;
    boundary_stop_pub_->publish(feedback);
  }

  // A one-frame clear corridor is insufficient to restart a bus that has
  // already stopped at a near boundary stop. Confirm clearance while holding
  // the stopped pose. Never move or replace an active boundary-stop target.
  const auto final_outside_pose = debug_data_ptr_->stop_pose_by_drivable_area;
  const bool final_near_stop = final_outside_pose && autoware::motion_utils::calcSignedArcLength(
    full_traj_points, planner_data.ego_pose.position, final_outside_pose->position) <= 2.0;
  const bool boundary_guard_enabled = enable_outside_drivable_area_stop_ && !enable_skip_optimization_;
  // Stay below the stationary close-pass speed threshold throughout
  // the surveyed approach. Downstream velocity smoothing handles entry.
  if (planner_data.header.frame_id == "map" && rosa::matches(vehicle_info_)) {
    for (auto & point : full_traj_points) {
      if (rosa::lowSide(point.pose, 0., tf2::getYaw(point.pose.orientation))) {
        point.longitudinal_velocity_mps = std::min(point.longitudinal_velocity_mps, 3.0F);
      }
    }
  }
  const bool stopped_for_confirmation = isStoppedForBoundaryConfirmation(
    std::hypot(twist.linear.x, twist.linear.y), twist.angular.z);
  const bool confirmation_hold = boundary_guard_enabled && boundary_clearance_confirmation_.update(
    now().seconds(), final_near_stop,
    stopped_for_confirmation && (near_stop || final_near_stop));
  if (confirmation_hold) {
    if (!boundary_confirmation_hold_pose_) {
      boundary_confirmation_hold_pose_ = planner_data.ego_pose;
    }
    const auto & hold_pose = *boundary_confirmation_hold_pose_;
    const size_t hold_seg = trajectory_utils::findEgoSegmentIndex(
      full_traj_points, hold_pose, ego_nearest_param_);
    const double hold_offset = autoware::motion_utils::calcLongitudinalOffsetToSegment(
      full_traj_points, hold_seg, hold_pose.position);
    const auto inserted = autoware::motion_utils::insertTargetPoint(
      hold_seg, hold_offset, full_traj_points);
    const size_t hold_idx = inserted.value_or(hold_seg);
    for (size_t i = hold_idx; i < full_traj_points.size(); ++i) {
      full_traj_points.at(i).longitudinal_velocity_mps = 0.0;
    }
    using Factor = autoware_internal_planning_msgs::msg::PlanningFactor;
    // Preserve any farther boundary violation alongside the earlier hold.
    // Publishing a separate hold-only array can replace the original reason
    // in subscribers using keep-last(1), hiding the still-active boundary check.
    auto feedback = last_boundary_feedback_;
    feedback.header = planner_data.header;
    feedback.header.stamp = now();
    Factor factor;
    factor.module = "path_optimizer";
    factor.behavior = Factor::STOP;
    factor.detail = "boundary_clearance_confirmation";
    factor.is_driving_forward = true;
    autoware_internal_planning_msgs::msg::ControlPoint point;
    point.pose = full_traj_points.at(hold_idx).pose;
    point.velocity = 0.0;
    point.distance = autoware::motion_utils::calcSignedArcLength(
      full_traj_points, planner_data.ego_pose.position, point.pose.position);
    factor.control_points.push_back(point);
    feedback.factors.push_back(factor);
    boundary_stop_pub_->publish(feedback);
  } else {
    boundary_confirmation_hold_pose_.reset();
  }


  // 4. set zero velocity after stop point
  setZeroVelocityAfterStopPoint(full_traj_points);

  // 5. publish debug data
  publishDebugData(planner_data.header);
  updater_.force_update();

  // publish calculation_time
  // NOTE: This function must be called after measuring onPath calculation time
  debug_calculation_time_float_pub_->publish(createFloat64Stamped(now(), stop_watch_.toc()));

  const auto output_traj_msg =
    autoware::motion_utils::convertToTrajectory(full_traj_points, path_ptr->header);
  traj_pub_->publish(output_traj_msg);
  published_time_publisher_->publish_if_subscribed(traj_pub_, output_traj_msg.header.stamp);
}

bool PathOptimizer::checkInputPath(const Path & path, rclcpp::Clock clock) const
{
  if (path.points.size() < 2) {
    RCLCPP_INFO_SKIPFIRST_THROTTLE(get_logger(), clock, 5000, "Path points size is less than 1.");
    return false;
  }

  if (path.left_bound.empty() || path.right_bound.empty()) {
    RCLCPP_INFO_SKIPFIRST_THROTTLE(
      get_logger(), clock, 5000, "Left or right bound in path is empty.");
    return false;
  }

  return true;
}

void PathOptimizer::onCheckPathOptimizationValid(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (is_optimization_failed_) {
    const std::string error_msg =
      "[Path Optimizer]: Emergency Brake due to prolonged MPT Optimizer failure";
    const auto diag_level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    stat.summary(diag_level, error_msg);
  } else {
    const std::string error_msg = "[Path Optimizer]: MPT Optimizer successful";
    const auto diag_level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    stat.summary(diag_level, error_msg);
  }
}

PlannerData PathOptimizer::createPlannerData(
  const Path & path, const Odometry::ConstSharedPtr ego_odom_ptr) const
{
  // create planner data
  PlannerData planner_data;
  planner_data.header = path.header;
  planner_data.traj_points = trajectory_utils::convertToTrajectoryPoints(path.points);
  planner_data.left_bound = path.left_bound;
  if (path.header.frame_id == "map" && rosa::matches(vehicle_info_)) {
    rosa::applySurvey(planner_data.left_bound);
  }
  planner_data.right_bound = path.right_bound;
  planner_data.ego_pose = ego_odom_ptr->pose.pose;
  planner_data.ego_vel = ego_odom_ptr->twist.twist.linear.x;

  debug_data_ptr_->ego_pose = planner_data.ego_pose;
  return planner_data;
}

std::vector<TrajectoryPoint> PathOptimizer::generateOptimizedTrajectory(
  const PlannerData & planner_data, const bool reset_previous)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // 1. calculate trajectory with MPT
  //    NOTE: This function may return previously optimized trajectory points.
  //          Also, velocity on some points will not be updated for a logic purpose.
  bool reset_for_replacement = false;
  if (boundary_reset_request_) {
    const auto age = (now() - rclcpp::Time(boundary_reset_request_->stamp)).seconds();
    if (age < 0.0 || age > 1.0 || !enable_drivable_area_recovery_) {
      boundary_reset_request_.reset();
    } else if (
      planner_data.header.frame_id == boundary_reset_request_->frame_id &&
      rclcpp::Time(planner_data.header.stamp) >= rclcpp::Time(boundary_reset_request_->stamp) &&
      std::isfinite(planner_data.ego_vel) && std::abs(planner_data.ego_vel) <= 0.1) {
      reset_for_replacement = true;
      boundary_reset_request_.reset();
      drivable_area_recovery_.reset();
      // This request itself is the cold retry; do not run it twice in this callback.
      (void)drivable_area_recovery_.update(now().seconds(), true, true);
      RCLCPP_INFO(get_logger(), "Boundary-stop recovery: optimize replacement from current pose");
    }
  }
  const bool cold_retry = reset_for_replacement || reset_previous;
  const bool stationary = std::isfinite(planner_data.ego_vel) && std::abs(planner_data.ego_vel) <= 0.05;
  if (!stationary) {
    stationary_recovery_reference_.reset();
  } else if (cold_retry) {
    if (auto previous = mpt_optimizer_ptr_->getPrevOptimizedTrajectoryPoints()) {
      // A cold solve discards its numerical history. A failed attempt must still hold
      // the stopped controller on its existing geometry, even when the raw input is offset.
      stationary_recovery_reference_ = std::move(previous);
      for (auto & point : *stationary_recovery_reference_) {
        point.longitudinal_velocity_mps = 0.0;
        point.acceleration_mps2 = 0.0;
      }
    }
  }
  auto optimized_traj_points = optimizeTrajectory(planner_data, cold_retry);
  if (stationary_recovery_reference_) {
    if (mpt_optimizer_ptr_->getPrevOptimizedTrajectoryPoints()) {
      stationary_recovery_reference_.reset();
    } else {
      optimized_traj_points = *stationary_recovery_reference_;
    }
  }
  const auto outside = findFirstOutsideDrivableArea(planner_data, optimized_traj_points);

  // 2. insert zero velocity when trajectory is over drivable area
  insertZeroVelocityOutsideDrivableArea(planner_data, optimized_traj_points, outside);

  // 3. publish debug marker
  publishDebugMarkerOfOptimization(optimized_traj_points);

  return optimized_traj_points;
}

std::vector<TrajectoryPoint> PathOptimizer::optimizeTrajectory(
  const PlannerData & planner_data, const bool reset_previous)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  is_optimization_failed_ = false;
  const auto & p = planner_data;

  // 1. check if replan (= optimization) is required
  const bool is_replan_required = [&]() {
    const bool reset_prev_optimization = replan_checker_ptr_->isResetRequired(planner_data);
    if (reset_previous || enable_reset_prev_optimization_ || reset_prev_optimization) {
      // A normal path reset can start a different route.
      if (!reset_previous) stationary_recovery_reference_.reset();
      resetPreviousData();
      return true;
    }
    if (next_stopped_probe_ != 0) return true;
    if (const auto solved_stop = mpt_optimizer_ptr_->getSolvedInputStopPose()) {
      const auto idx = trajectory_utils::findEgoIndex(
        planner_data.traj_points, *solved_stop, ego_nearest_param_);
      // A released/moved input stop needs a newly solved forward path. Merely
      // refreshing velocities on a cached stopped prefix cannot authorize motion.
      if (planner_data.traj_points[idx].longitudinal_velocity_mps > 1e-6) {
        if (!boundary_horizon_stop_pose_) return true;
        // Our own boundary stop is probed with a full solve on the ordinary
        // replan schedule. Current geometry is still checked on every callback.
      }
    }
    if (replan_checker_ptr_->isReplanRequired(planner_data, now())) return true;
    if (!enable_skip_optimization_ && enable_outside_drivable_area_stop_) {
      // A cache interval is only valid while its geometry fits the current
      // corridor. Moving object bounds can invalidate it between scheduled
      // solves. Attempt a fresh constrained solution before publishing a stop
      // caused solely by that obsolete geometry. Failure still goes through
      // the unchanged current-bound and final published-footprint checks.
      autoware_utils::ScopedTimeTrack check("checkCachedGeometry", *time_keeper_);
      auto cached = getPrevOptimizedTrajectory(p.traj_points);
      applyInputVelocity(cached, p.traj_points, p.ego_pose);
      if (findFirstOutsideDrivableArea(p, cached) ||
          findFirstOutsideDrivableArea(p, extendTrajectory(p.traj_points, cached))) {
        return true;
      }
    }
    return false;
  }();
  replan_checker_ptr_->updateData(planner_data, is_replan_required, now());
  if (!is_replan_required) {
    auto cached_geometry = getPrevOptimizedTrajectory(p.traj_points);
    // Reusing geometry must not retain old traffic stops or speed limits.
    // Current bounds are checked by generateOptimizedTrajectory on every input.
    applyInputVelocity(cached_geometry, p.traj_points, p.ego_pose);
    const double elapsed = conditional_timer_->getElapsedTime().count();
    is_optimization_failed_ = elapsed > solver_failure_timeout_s;
    if (!enable_skip_optimization_ &&
        (is_optimization_failed_ || !mpt_optimizer_ptr_->getPrevOptimizedTrajectoryPoints())) {
      // The interval between solves cannot refresh an expired/absent solution.
      for (auto & point : cached_geometry) point.longitudinal_velocity_mps = 0.0;
    }
    if (!enable_skip_optimization_ && enable_outside_drivable_area_stop_) {
      limitSpeedDuringSolverFailure(cached_geometry, elapsed, solver_failure_deceleration_);
    }
    return cached_geometry;
  }

  if (enable_skip_optimization_) {
    return p.traj_points;
  }

  // 2. make trajectory kinematically-feasible and collision-free (= inside the drivable area)
  //    with model predictive trajectory
  // At rest, several failed 450 ms solves in one callback can starve the
  // trajectory watchdog. Carry only the next probe index across inputs.
  // Rebuild every candidate from the current bounds, path, and measured pose.
  const bool split_probes = spread_stopped_recovery_ && enable_outside_drivable_area_stop_ &&
    mpt_optimizer_ptr_->canOptimizeToInputStop() && std::abs(p.ego_vel) <= 0.05;
  const size_t first_probe = split_probes ? next_stopped_probe_ : 0;
  next_stopped_probe_ = 0;
  bool attempted_probe = false;
  auto solve = [&](const PlannerData & input, size_t index)
    -> std::optional<std::vector<TrajectoryPoint>> {
    if (split_probes) {
      if (index < first_probe) return std::nullopt;
      if (attempted_probe) {
        if (next_stopped_probe_ == 0) next_stopped_probe_ = index;
        return std::nullopt;
      }
      attempted_probe = true;
    }
    return mpt_optimizer_ptr_->optimizeTrajectory(input);
  };
  auto mpt_traj = solve(planner_data, 0);
  if (mpt_traj) {
    boundary_horizon_stop_pose_.reset();
  } else if (enable_outside_drivable_area_stop_ &&
             mpt_optimizer_ptr_->canOptimizeToInputStop()) {
    // A future occupied corridor can make the full horizon infeasible even
    // though a safe stopping path exists before it. Solve that shorter problem
    // NOW, with the same current bounds, body and kinematic constraints, rather
    // than driving on until the existing three-second failure timeout places
    // a zero-velocity target under a moving vehicle. No old solution is renewed.
    auto previous = getPrevOptimizedTrajectory(p.traj_points);
    const auto outside = findFirstOutsideDrivableArea(p, previous);
    std::optional<double> safe_stop_s;
    if (outside) {
      safe_stop_s = autoware::motion_utils::calcSignedArcLength(previous, 0, *outside) -
        vehicle_stop_margin_outside_drivable_area_;
    }
    // A released traffic stop can leave a short solved prefix even while
    // the full horizon remains infeasible. Before its terminal zero reaches
    // the moving vehicle, try extending it to at least one bus length. The endpoint
    // is a stop, never a raw reference or an extrapolation of the old path.
    // Retain any earlier input stop and both footprint validations.
    if (!outside && std::isfinite(p.ego_vel) && p.ego_vel > 0.05 &&
        mpt_optimizer_ptr_->getSolvedInputStopPose() && previous.size() > 1) {
      const double remaining = autoware::motion_utils::calcSignedArcLength(
        previous, p.ego_pose.position, previous.back().pose.position);
      const double length = vehicle_info_.vehicle_length_m;
      if (remaining > 0.0 && remaining < 2.0 * length) {
        auto limited = p;
        const double ego_s = autoware::motion_utils::calcSignedArcLength(
          limited.traj_points, 0, p.ego_pose.position);
        const double distance = std::max(remaining + mpt_optimizer_ptr_->getDeltaArcLength(), length);
        const auto idx = autoware::motion_utils::insertTargetPoint(
          0, ego_s + distance, limited.traj_points);
        if (idx) {
          limited.traj_points.at(*idx).longitudinal_velocity_mps = 0.0;
          setZeroVelocityAfterStopPoint(limited.traj_points);
          auto candidate = solve(limited, 6);
          if (candidate && !findFirstOutsideDrivableArea(limited, *candidate) &&
              !findFirstOutsideDrivableArea(limited,
                trajectory_utils::resampleOptimizedTrajectoryPoints(
                  *candidate, traj_param_.output_delta_arc_length))) {
            boundary_horizon_stop_pose_ = candidate->back().pose;
            RCLCPP_INFO(get_logger(), "Validated moving stop prefix: %.2fm requested", distance);
            mpt_traj = std::move(candidate);
          }
        }
      }
    }
    if (boundary_horizon_stop_pose_) {
      const double previous_stop_s = autoware::motion_utils::calcSignedArcLength(
        previous, 0, previous.size() - 1);
      safe_stop_s = safe_stop_s ? std::min(*safe_stop_s, previous_stop_s) : previous_stop_s;
    }
    const bool needs_initial_stopping_path =
      !mpt_optimizer_ptr_->getPrevOptimizedTrajectoryPoints() ||
      (std::isfinite(p.ego_vel) && std::abs(p.ego_vel) <= 0.05 &&
       autoware::motion_utils::calcSignedArcLength(
         previous, p.ego_pose.position, previous.back().pose.position) >= -0.5 &&
       autoware::motion_utils::calcSignedArcLength(
         previous, p.ego_pose.position, previous.back().pose.position) <= 2.0);
    if (!safe_stop_s && needs_initial_stopping_path) {
      // A new route has no solved forward geometry yet; an earlier service
      // trajectory may also end before the blocked corridor. Use the current
      // reference only to locate a conservative stopping target, never as an
      // executable fallback. Sampling at the optimizer's spacing makes its
      // forward footprint-check horizon independent of input path density.
      // Preserve an existing approach-to-stop path until arrival; a failed
      // full solve must not replace it with a different provisional horizon.
      auto reference = trajectory_utils::resampleOptimizedTrajectoryPoints(
        p.traj_points, mpt_optimizer_ptr_->getDeltaArcLength());
      if (const auto reference_outside = findFirstOutsideDrivableArea(p, reference)) {
        safe_stop_s = autoware::motion_utils::calcSignedArcLength(
          reference, 0, *reference_outside) - vehicle_stop_margin_outside_drivable_area_;
        previous = std::move(reference);
      }
    }
    if (safe_stop_s) {
      for (size_t retry = 0; retry < 3 && !mpt_traj; ++retry) {
        auto stopped_geometry = previous;
        const double stop_s = *safe_stop_s - static_cast<double>(retry);
        const auto stop_idx = autoware::motion_utils::insertTargetPoint(
          0, stop_s, stopped_geometry);
        if (!stop_idx) break;
        const auto stop_pose = stopped_geometry[*stop_idx].pose;
        const double ahead = autoware::motion_utils::calcSignedArcLength(
          stopped_geometry, p.ego_pose.position, stop_pose.position);
        if (ahead < 2.0) break;
        auto stopping_data = p;
        const size_t segment = trajectory_utils::findEgoSegmentIndex(
          stopping_data.traj_points, stop_pose, ego_nearest_param_);
        trajectory_utils::insertStopPoint(stopping_data.traj_points, stop_pose, segment);
        setZeroVelocityAfterStopPoint(stopping_data.traj_points);
        auto candidate = solve(stopping_data, 1 + retry);
        if (candidate && !findFirstOutsideDrivableArea(stopping_data, *candidate) &&
            !findFirstOutsideDrivableArea(stopping_data,
              trajectory_utils::resampleOptimizedTrajectoryPoints(
                *candidate, traj_param_.output_delta_arc_length))) {
          mpt_traj = std::move(candidate);
          boundary_horizon_stop_pose_ = mpt_traj->back().pose;
        }
      }
    }
    // Once the vehicle has reached the previous stopping horizon, that old
    // endpoint must not permanently pin every future recovery attempt. A
    // reference centreline may itself be outside while a laterally optimized
    // body fits (recorded stop400). Use it only to select bounded stop targets;
    // never publish raw reference geometry or skip the full-body checks.
    if (!mpt_traj && needs_initial_stopping_path &&
        std::isfinite(p.ego_vel) && std::abs(p.ego_vel) <= 0.05) {
      const double body_length = vehicle_info_.vehicle_length_m;
      const double ego_s = autoware::motion_utils::calcSignedArcLength(
        p.traj_points, 0, p.ego_pose.position);
      size_t probe_index = 3;
      for (const double lengths : {2.0, 1.0}) {
        ++probe_index;
        auto target_geometry = p.traj_points;
        const auto index = autoware::motion_utils::insertTargetPoint(
          0, ego_s + lengths * body_length, target_geometry);
        if (!index) continue;
        const auto stop_pose = target_geometry[*index].pose;
        auto stopping_data = p;
        const size_t segment = trajectory_utils::findEgoSegmentIndex(
          stopping_data.traj_points, stop_pose, ego_nearest_param_);
        trajectory_utils::insertStopPoint(stopping_data.traj_points, stop_pose, segment);
        setZeroVelocityAfterStopPoint(stopping_data.traj_points);
        auto candidate = solve(stopping_data, probe_index);
        if (candidate && !findFirstOutsideDrivableArea(stopping_data, *candidate) &&
            !findFirstOutsideDrivableArea(stopping_data,
              trajectory_utils::resampleOptimizedTrajectoryPoints(
                *candidate, traj_param_.output_delta_arc_length))) {
          mpt_traj = std::move(candidate);
          boundary_horizon_stop_pose_ = mpt_traj->back().pose;
          RCLCPP_INFO(get_logger(), "Validated new stopping horizon after arrival: %.2fm ahead",
            lengths * body_length);
          break;
        }
      }
    }
  }

  const double elapsed_time = conditional_timer_->getElapsedTime().count();
  const bool solver_timed_out = elapsed_time > solver_failure_timeout_s;

  auto optimized_traj_points = [&]() {
    if (mpt_traj) {
      return *mpt_traj;
    }
    // Keep the last validated geometry on failure. Switching to the raw input
    // after the timeout can move the controller reference sideways in one frame.
    return getPrevOptimizedTrajectory(p.traj_points);
  }();

  const bool optimized_traj_failed = !static_cast<bool>(mpt_traj);
  conditional_timer_->update(optimized_traj_failed);
  is_optimization_failed_ = optimized_traj_failed && solver_timed_out;

  // 3. update velocity
  //    NOTE: When optimization failed or is skipped, velocity in trajectory points must
  //          be updated since velocity in input trajectory (path) may change.
  applyInputVelocity(optimized_traj_points, p.traj_points, planner_data.ego_pose);
  const bool hold_during_probes = optimized_traj_failed && (first_probe || next_stopped_probe_);
  if (hold_during_probes || is_optimization_failed_ ||
      (optimized_traj_failed && !mpt_optimizer_ptr_->getPrevOptimizedTrajectoryPoints())) {
    // An expired solution, or a failed first solve with no validated geometry,
    // is a stop. Keep the existing failure diagnostic and current-bound checks.
    for (auto & point : optimized_traj_points) point.longitudinal_velocity_mps = 0.0;
  }

  if (optimized_traj_failed && enable_outside_drivable_area_stop_) {
    limitSpeedDuringSolverFailure(optimized_traj_points, elapsed_time, solver_failure_deceleration_);
  }
  return optimized_traj_points;
}

std::vector<TrajectoryPoint> PathOptimizer::getPrevOptimizedTrajectory(
  const std::vector<TrajectoryPoint> & traj_points) const
{
  const auto prev_optimized_traj_points = mpt_optimizer_ptr_->getPrevOptimizedTrajectoryPoints();
  if (prev_optimized_traj_points) {
    return *prev_optimized_traj_points;
  }
  return traj_points;
}

void PathOptimizer::applyInputVelocity(
  std::vector<TrajectoryPoint> & output_traj_points,
  const std::vector<TrajectoryPoint> & input_traj_points,
  const geometry_msgs::msg::Pose & ego_pose) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // trim to ego-pose
  const size_t ego_seg_idx_output_traj =
    trajectory_utils::findEgoSegmentIndex(output_traj_points, ego_pose, ego_nearest_param_);
  output_traj_points = autoware::motion_utils::cropBackwardPoints(
    output_traj_points, ego_pose.position, ego_seg_idx_output_traj,
    traj_param_.output_backward_traj_length);

  // crop forward for faster calculation
  const auto forward_cropped_input_traj_points = [&]() {
    const double optimized_traj_length = mpt_optimizer_ptr_->getTrajectoryLength();
    constexpr double margin_traj_length = 10.0;

    const size_t ego_seg_idx =
      trajectory_utils::findEgoSegmentIndex(input_traj_points, ego_pose, ego_nearest_param_);
    const auto cropped_points = autoware::motion_utils::cropForwardPoints(
      input_traj_points, ego_pose.position, ego_seg_idx,
      optimized_traj_length + margin_traj_length);

    if (cropped_points.size() < 2) {
      return input_traj_points;
    }
    return cropped_points;
  }();

  // update velocity
  const auto segment_length_vec = calcSegmentLengthVector(forward_cropped_input_traj_points);
  const double mpt_delta_arc_length = mpt_optimizer_ptr_->getDeltaArcLength();
  size_t input_traj_start_idx = trajectory_utils::findEgoSegmentIndex(
    forward_cropped_input_traj_points, output_traj_points.front().pose, ego_nearest_param_);
  for (size_t i = 0; i < output_traj_points.size(); i++) {
    // NOTE: input_traj_start/end_idx is calculated for efficient index calculation
    const size_t input_traj_end_idx = [&]() {
      double sum_segment_length = 0.0;
      for (size_t j = input_traj_start_idx + 1; j < segment_length_vec.size(); ++j) {
        sum_segment_length += segment_length_vec.at(j);
        if (mpt_delta_arc_length < sum_segment_length) {
          return j + 1;
        }
      }
      return forward_cropped_input_traj_points.size() - 1;
    }();

    const auto nearest_traj_point = [&]() {
      if (input_traj_start_idx == input_traj_end_idx) {
        return forward_cropped_input_traj_points.at(input_traj_start_idx);
      }

      // crop forward and backward for efficient calculation
      const auto cropped_input_traj_points = std::vector<TrajectoryPoint>{
        forward_cropped_input_traj_points.begin() + input_traj_start_idx,
        forward_cropped_input_traj_points.begin() + input_traj_end_idx + 1};
      assert(2 <= cropped_input_traj_points.size());

      const size_t nearest_seg_idx = trajectory_utils::findEgoSegmentIndex(
        cropped_input_traj_points, output_traj_points.at(i).pose, ego_nearest_param_);
      input_traj_start_idx += nearest_seg_idx;

      return cropped_input_traj_points.at(nearest_seg_idx);
    }();

    // calculate velocity with zero order hold
    output_traj_points.at(i).longitudinal_velocity_mps =
      nearest_traj_point.longitudinal_velocity_mps;
  }

  // insert stop point explicitly
  const auto stop_idx =
    autoware::motion_utils::searchZeroVelocityIndex(forward_cropped_input_traj_points);
  if (stop_idx) {
    const auto & input_stop_pose = forward_cropped_input_traj_points.at(stop_idx.value()).pose;
    // NOTE: autoware::motion_utils::findNearestSegmentIndex is used instead of
    // trajectory_utils::findEgoSegmentIndex
    //       for the case where input_traj_points is much longer than output_traj_points, and the
    //       former has a stop point but the latter will not have.
    const auto stop_seg_idx = autoware::motion_utils::findNearestSegmentIndex(
      output_traj_points, input_stop_pose, ego_nearest_param_.dist_threshold,
      ego_nearest_param_.yaw_threshold);

    // calculate and insert stop pose on output trajectory
    const bool is_stop_point_inside_trajectory = [&]() {
      if (!stop_seg_idx) {
        return false;
      }
      if (*stop_seg_idx == output_traj_points.size() - 2) {
        const double signed_projected_length_to_segment =
          autoware::motion_utils::calcLongitudinalOffsetToSegment(
            output_traj_points, *stop_seg_idx, input_stop_pose.position);
        const double segment_length = autoware::motion_utils::calcSignedArcLength(
          output_traj_points, *stop_seg_idx, *stop_seg_idx + 1);
        if (segment_length < signed_projected_length_to_segment) {
          // NOTE: input_stop_pose is outside output_traj_points.
          return false;
        }
      }
      return true;
    }();
    if (is_stop_point_inside_trajectory) {
      trajectory_utils::insertStopPoint(output_traj_points, input_stop_pose, *stop_seg_idx);
    }
  }
  if (mpt_optimizer_ptr_->getSolvedInputStopPose()) {
    // This geometry was solved only as far as the upstream stop. Preserve its
    // terminal zero until a successful replacement extends the validated path.
    output_traj_points.back().longitudinal_velocity_mps = 0.0;
  }
}

std::optional<size_t> PathOptimizer::findFirstOutsideDrivableArea(
  const PlannerData & planner_data,
  const std::vector<TrajectoryPoint> & optimized_traj_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  if (optimized_traj_points.empty()) {
    return std::nullopt;
  }

  // 1. calculate ego_index nearest to optimized_traj_points
  const size_t ego_idx = trajectory_utils::findEgoIndex(
    optimized_traj_points, planner_data.ego_pose, ego_nearest_param_);

  // 2. calculate an end point to check being outside the drivable area
  // NOTE: Some terminal trajectory points tend to be outside the drivable area when
  //       they have high curvature.
  //       Therefore, these points should be ignored to check if being outside the drivable area
  constexpr int num_points_ignore_drivable_area = 5;
  const int end_idx = mpt_optimizer_ptr_->getSolvedInputStopPose()
    ? static_cast<int>(optimized_traj_points.size())
    : std::min(
        static_cast<int>(optimized_traj_points.size()) - 1,
        mpt_optimizer_ptr_->getNumberOfPoints() - num_points_ignore_drivable_area);

  if (end_idx <= static_cast<int>(ego_idx)) return std::nullopt;
  for (size_t i = ego_idx; i < static_cast<size_t>(end_idx); ++i) {
    const auto & traj_point = optimized_traj_points.at(i);

    // check if the footprint is outside the drivable area
    const bool is_outside = geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
      traj_point.pose, planner_data.left_bound, planner_data.right_bound, vehicle_info_,
      use_footprint_polygon_for_outside_drivable_area_check_);

    if (is_outside && i == ego_idx && i + 1 < optimized_traj_points.size()) {
      // Nearest sample can be on the already traversed side of the rear axle.
      // Only discard that sample, never an ahead hazard with a negative buffered stop.
      const auto & ego = planner_data.ego_pose;
      const auto & start = traj_point.pose.position;
      const auto & end = optimized_traj_points.at(i + 1).pose.position;
      const double dx = end.x - start.x, dy = end.y - start.y;
      const double along = (ego.position.x - start.x) * dx + (ego.position.y - start.y) * dy;
      const double length_sq = dx * dx + dy * dy;
      if (along > 0.0 && along < length_sq && length_sq <= 1.01 &&
          traj_point.longitudinal_velocity_mps >= 0.0) {
        const auto projected = autoware::motion_utils::calcLongitudinalOffsetPose(
          optimized_traj_points, i, along / std::sqrt(length_sq));
        const auto clear = [&](const auto & pose) {
          return !geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
            pose, planner_data.left_bound, planner_data.right_bound, vehicle_info_,
            use_footprint_polygon_for_outside_drivable_area_check_);
        };
        if (projected && clear(*projected) && clear(ego)) {
          RCLCPP_DEBUG(get_logger(), "Passed boundary sample %.3f m behind", along / std::sqrt(length_sq));
          continue;
        }
      }
    }
    if (is_outside) {
      return i;
    }
  }
  return std::nullopt;
}

void PathOptimizer::insertZeroVelocityOutsideDrivableArea(
  const PlannerData & planner_data, std::vector<TrajectoryPoint> & optimized_traj_points,
  const std::optional<size_t> first_outside_idx) const
{
  using Factor = autoware_internal_planning_msgs::msg::PlanningFactor;
  autoware_internal_planning_msgs::msg::PlanningFactorArray feedback;
  feedback.header = planner_data.header;
  feedback.header.stamp = now();

  if (first_outside_idx) {
    debug_data_ptr_->stop_pose_by_drivable_area = optimized_traj_points.at(*first_outside_idx).pose;
    const auto stop_idx = [&]() {
      const auto dist =
        autoware::motion_utils::calcSignedArcLength(optimized_traj_points, 0, *first_outside_idx);
      const auto dist_with_margin = dist - vehicle_stop_margin_outside_drivable_area_;
      const auto first_outside_idx_with_margin =
        autoware::motion_utils::insertTargetPoint(0, dist_with_margin, optimized_traj_points);
      if (first_outside_idx_with_margin) {
        return *first_outside_idx_with_margin;
      }
      return *first_outside_idx;
    }();

    publishVirtualWall(optimized_traj_points.at(stop_idx).pose);

    if (enable_outside_drivable_area_stop_) {
      for (size_t i = stop_idx; i < optimized_traj_points.size(); ++i) {
        optimized_traj_points.at(i).longitudinal_velocity_mps = 0.0;
      }
      if (enable_drivable_area_recovery_) {
        Factor factor;
        factor.module = "path_optimizer";
        factor.behavior = Factor::STOP;
        factor.detail = "outside_drivable_area";
        factor.is_driving_forward = true;
        autoware_internal_planning_msgs::msg::ControlPoint point;
        point.pose = optimized_traj_points.at(stop_idx).pose;
        point.velocity = 0.0;
        point.distance = autoware::motion_utils::calcSignedArcLength(
          optimized_traj_points, planner_data.ego_pose.position, point.pose.position);
        factor.control_points.push_back(point);
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 200, "Boundary first_hit=%.3f buffered_stop=%.3f margin=%.3f",
          autoware::motion_utils::calcSignedArcLength(
            optimized_traj_points, planner_data.ego_pose.position,
            debug_data_ptr_->stop_pose_by_drivable_area->position),
          point.distance, vehicle_stop_margin_outside_drivable_area_);
        feedback.factors.push_back(factor);
      }
    }
  } else {
    debug_data_ptr_->stop_pose_by_drivable_area = std::nullopt;
  }
  // Empty feedback explicitly clears a resolved stop. The consumer also expires stale data.
  last_boundary_feedback_ = feedback;
  boundary_stop_pub_->publish(feedback);
}

void PathOptimizer::publishVirtualWall(const geometry_msgs::msg::Pose & stop_pose) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  auto virtual_wall_marker = autoware::motion_utils::createStopVirtualWallMarker(
    stop_pose, "outside drivable area", now(), 0, vehicle_info_.max_longitudinal_offset_m);
  if (!enable_outside_drivable_area_stop_) {
    virtual_wall_marker.markers.front().color =
      autoware_utils::create_marker_color(0.0, 1.0, 0.0, 0.5);
  }

  virtual_wall_pub_->publish(virtual_wall_marker);
}

void PathOptimizer::publishDebugMarkerOfOptimization(
  const std::vector<TrajectoryPoint> & traj_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  if (!enable_pub_debug_marker_) {
    return;
  }

  // debug marker
  time_keeper_->start_track("getDebugMarker");
  const auto debug_marker =
    getDebugMarker(*debug_data_ptr_, traj_points, vehicle_info_, enable_pub_extra_debug_marker_);
  time_keeper_->end_track("getDebugMarker");

  time_keeper_->start_track("publishDebugMarker");
  debug_markers_pub_->publish(debug_marker);
  time_keeper_->end_track("publishDebugMarker");
}

std::vector<TrajectoryPoint> PathOptimizer::extendTrajectory(
  const std::vector<TrajectoryPoint> & traj_points,
  const std::vector<TrajectoryPoint> & optimized_traj_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  if (stationary_recovery_reference_ || mpt_optimizer_ptr_->getSolvedInputStopPose()) {
    // A stationary recovery reference remains zero along its entire length.
    // The upstream stop is the end of the solved, executable trajectory.
    // Appending an unoptimized reference beyond it can alter the terminal
    // footprint during interpolation. A released stop requires a new solve.
    return trajectory_utils::resampleOptimizedTrajectoryPoints(
      optimized_traj_points, traj_param_.output_delta_arc_length);
  }

  const auto & joint_start_pose = optimized_traj_points.back().pose;

  // calculate end idx of optimized points on path points
  const size_t joint_start_traj_seg_idx =
    trajectory_utils::findEgoSegmentIndex(traj_points, joint_start_pose, ego_nearest_param_);

  // crop trajectory for extension
  constexpr double joint_traj_max_length_for_smoothing = 15.0;
  constexpr double joint_traj_min_length_for_smoothing = 5.0;
  const auto joint_end_traj_point_idx = trajectory_utils::getPointIndexAfter(
    traj_points, joint_start_pose.position, joint_start_traj_seg_idx,
    joint_traj_max_length_for_smoothing, joint_traj_min_length_for_smoothing);
  if (!joint_end_traj_point_idx) {
    return trajectory_utils::resampleOptimizedTrajectoryPoints(
      optimized_traj_points, traj_param_.output_delta_arc_length);
  }

  // calculate full trajectory points
  const auto full_traj_points = [&]() {
    auto extended_traj_points = std::vector<TrajectoryPoint>{
      traj_points.begin() + *joint_end_traj_point_idx, traj_points.end()};

    if (!extended_traj_points.empty() && !optimized_traj_points.empty()) {
      // NOTE: Without this code, if optimized_traj_points's back is non zero velocity and
      // extended_traj_points' front
      //       is zero velocity, the zero velocity will be inserted in the whole joint trajectory.
      //       The input stop point will be inserted explicitly in the latter part.
      extended_traj_points.front().longitudinal_velocity_mps =
        optimized_traj_points.back().longitudinal_velocity_mps;
    }
    return concatVectors(optimized_traj_points, extended_traj_points);
  }();

  // resample trajectory points
  auto resampled_traj_points = trajectory_utils::resampleOptimizedTrajectoryPoints(
    full_traj_points, traj_param_.output_delta_arc_length);

  // update stop velocity on joint
  for (size_t i = joint_start_traj_seg_idx + 1; i <= *joint_end_traj_point_idx; ++i) {
    if (hasZeroVelocity(traj_points.at(i))) {
      if (i != 0 && !hasZeroVelocity(traj_points.at(i - 1))) {
        // Here is when current point is 0 velocity, but previous point is not 0 velocity.
        const auto & input_stop_pose = traj_points.at(i).pose;
        const size_t stop_seg_idx = trajectory_utils::findEgoSegmentIndex(
          resampled_traj_points, input_stop_pose, ego_nearest_param_);

        // calculate and insert stop pose on output trajectory
        trajectory_utils::insertStopPoint(resampled_traj_points, input_stop_pose, stop_seg_idx);
      }
    }
  }

  // debug_data_ptr_->extended_traj_points =
  //   extended_traj_points ? *extended_traj_points : std::vector<TrajectoryPoint>();
  return resampled_traj_points;
}

void PathOptimizer::publishDebugData(const Header & header) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // publish trajectories
  const auto debug_extended_traj =
    autoware::motion_utils::convertToTrajectory(debug_data_ptr_->extended_traj_points, header);
  debug_extended_traj_pub_->publish(debug_extended_traj);
}
}  // namespace autoware::path_optimizer

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::path_optimizer::PathOptimizer)
