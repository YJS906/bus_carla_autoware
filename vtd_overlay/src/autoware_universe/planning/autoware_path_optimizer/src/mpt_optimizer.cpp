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
#include <selfcar/trajectory_safety/rosa_contour.hpp>
#include "autoware/path_optimizer/mpt_optimizer.hpp"
#ifdef CARLA_BUS_USE_PIQP
#include "autoware/path_optimizer/utils/interior_qp.hpp"
#endif
#include "autoware/path_optimizer/utils/osqp_sparsity.hpp"
#include "autoware/path_optimizer/utils/exact_redundancy.hpp"

#include "autoware/interpolation/spline_interpolation.hpp"
#include "autoware/interpolation/spline_interpolation_points_2d.hpp"
#include "autoware/motion_utils/trajectory/conversion.hpp"
#include "autoware/motion_utils/trajectory/trajectory.hpp"
#include "autoware/path_optimizer/utils/geometry_utils.hpp"
#include "autoware/path_optimizer/utils/road_clearance.hpp"
#include "autoware/path_optimizer/utils/trajectory_utils.hpp"

#include <autoware_utils/math/normalization.hpp>
#include <rclcpp/logging.hpp>
#include <tf2/utils.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace autoware::path_optimizer
{
namespace
{
std::tuple<std::vector<double>, std::vector<double>> calcVehicleCirclesByUniformCircle(
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info, const size_t circle_num,
  const double radius_ratio)
{
  const double lateral_offset =
    abs(vehicle_info.right_overhang_m - vehicle_info.left_overhang_m) / 2.0;
  const double radius = std::hypot(
                          vehicle_info.vehicle_length_m / static_cast<double>(circle_num) / 2.0,
                          vehicle_info.vehicle_width_m / 2.0 + lateral_offset) *
                        radius_ratio;
  const std::vector<double> radiuses(circle_num, radius);

  const double unit_lon_length = vehicle_info.vehicle_length_m / static_cast<double>(circle_num);
  std::vector<double> longitudinal_offsets;
  for (size_t i = 0; i < circle_num; ++i) {
    longitudinal_offsets.push_back(
      unit_lon_length / 2.0 + unit_lon_length * i - vehicle_info.rear_overhang_m);
  }

  return {radiuses, longitudinal_offsets};
}

std::tuple<std::vector<double>, std::vector<double>> calcVehicleCirclesByBicycleModel(
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info, const size_t circle_num,
  const double rear_radius_ratio, const double front_radius_ratio)
{
  if (circle_num < 2) {
    throw std::invalid_argument("circle_num is less than 2.");
  }
  const double lateral_offset =
    abs(vehicle_info.right_overhang_m - vehicle_info.left_overhang_m) / 2.0;
  // 1st circle (rear wheel)
  const double rear_radius =
    vehicle_info.vehicle_width_m / 2.0 + lateral_offset * rear_radius_ratio;
  const double rear_lon_offset = 0.0;

  // 2nd circle (front wheel)
  const double front_radius =
    std::hypot(
      vehicle_info.vehicle_length_m / static_cast<double>(circle_num) / 2.0,
      vehicle_info.vehicle_width_m / 2.0 + lateral_offset) *
    front_radius_ratio;

  const double unit_lon_length = vehicle_info.vehicle_length_m / static_cast<double>(circle_num);
  const double front_lon_offset =
    unit_lon_length / 2.0 + unit_lon_length * (circle_num - 1) - vehicle_info.rear_overhang_m;

  return {{rear_radius, front_radius}, {rear_lon_offset, front_lon_offset}};
}

std::tuple<std::vector<double>, std::vector<double>> calcVehicleCirclesByFittingUniformCircle(
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info, const size_t circle_num)
{
  if (circle_num < 2) {
    throw std::invalid_argument("circle_num is less than 2.");
  }
  const double lateral_offset =
    abs(vehicle_info.right_overhang_m - vehicle_info.left_overhang_m) / 2.0;
  const double radius = vehicle_info.vehicle_width_m / 2.0 + lateral_offset;
  std::vector<double> radiuses(circle_num, radius);

  const double unit_lon_length =
    vehicle_info.vehicle_length_m / static_cast<double>(circle_num - 1);
  std::vector<double> longitudinal_offsets;
  for (size_t i = 0; i < circle_num; ++i) {
    longitudinal_offsets.push_back(unit_lon_length * i - vehicle_info.rear_overhang_m);
  }

  return {radiuses, longitudinal_offsets};
}

std::vector<double> physicalBodyOffsets(
  const autoware::vehicle_info_utils::VehicleInfo & vehicle)
{
  const double rear = -vehicle.rear_overhang_m;
  const double front = vehicle.wheel_base_m + vehicle.front_overhang_m;
  const size_t segments = static_cast<size_t>(std::ceil(front - rear));
  std::vector<double> offsets;
  offsets.reserve(segments + 1);
  for (size_t i = 0; i <= segments; ++i) {
    offsets.push_back(rear + (front - rear) * static_cast<double>(i) / segments);
  }
  if (rosa::matches(vehicle)) {
    for (const auto & s : rosa::stations) offsets.push_back(s.x);
    std::sort(offsets.begin(), offsets.end());
  }
  return offsets;
}

std::tuple<Eigen::VectorXd, Eigen::VectorXd> extractBounds(
  const std::vector<ReferencePoint> & ref_points, const size_t l_idx, const double offset)
{
  Eigen::VectorXd ub_vec(ref_points.size());
  Eigen::VectorXd lb_vec(ref_points.size());
  for (size_t i = 0; i < ref_points.size(); ++i) {
    const auto & bounds = ref_points.at(i).bounds_on_constraints.at(l_idx);
    ub_vec(i) = bounds.upper_bound + offset;
    lb_vec(i) = bounds.lower_bound - offset;
  }
  return {ub_vec, lb_vec};
}

std::vector<double> toStdVector(const Eigen::VectorXd & eigen_vec)
{
  return {eigen_vec.data(), eigen_vec.data() + eigen_vec.rows()};
}

bool isLeft(const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Point & target_pos)
{
  const double base_theta = tf2::getYaw(pose.orientation);
  const double target_theta = autoware_utils::calc_azimuth_angle(pose.position, target_pos);
  const double diff_theta = autoware_utils::normalize_radian(target_theta - base_theta);
  return diff_theta > 0;
}

// NOTE: Regarding boundary's sign, left is positive, and right is negative
double calcLateralDistToBounds(
  const geometry_msgs::msg::Pose & pose, const std::vector<geometry_msgs::msg::Point> & bound,
  const double additional_offset, const bool is_left_bound = true)
{
  constexpr double max_lat_offset_for_left = 5.0;
  constexpr double min_lat_offset_for_left = -5.0;

  const double max_lat_offset = is_left_bound ? max_lat_offset_for_left : -max_lat_offset_for_left;
  const double min_lat_offset = is_left_bound ? min_lat_offset_for_left : -min_lat_offset_for_left;
  const auto max_lat_offset_point =
    autoware_utils::calc_offset_pose(pose, 0.0, max_lat_offset, 0.0).position;
  const auto min_lat_offset_point =
    autoware_utils::calc_offset_pose(pose, 0.0, min_lat_offset, 0.0).position;

  double closest_dist_to_bound = max_lat_offset;
  for (size_t i = 0; i < bound.size() - 1; ++i) {
    const auto intersect_point = autoware_utils::intersect(
      min_lat_offset_point, max_lat_offset_point, bound.at(i), bound.at(i + 1));
    if (intersect_point) {
      const bool is_point_left = isLeft(pose, *intersect_point);
      const double dist_to_bound =
        autoware_utils::calc_distance2d(pose.position, *intersect_point) *
        (is_point_left ? 1.0 : -1.0);

      // the bound which is closest to the centerline will be chosen
      const double tmp_dist_to_bound =
        is_left_bound ? dist_to_bound - additional_offset : dist_to_bound + additional_offset;
      if (std::abs(tmp_dist_to_bound) < std::abs(closest_dist_to_bound)) {
        closest_dist_to_bound = tmp_dist_to_bound;
      }
    }
  }

  return closest_dist_to_bound;
}
}  // namespace

MPTOptimizer::MPTParam::MPTParam(
  rclcpp::Node * node, const autoware::vehicle_info_utils::VehicleInfo & vehicle_info)
{
  {  // option
    steer_limit_constraint = node->declare_parameter<bool>("mpt.option.steer_limit_constraint");
    enable_warm_start = node->declare_parameter<bool>("mpt.option.enable_warm_start");
    enable_manual_warm_start = node->declare_parameter<bool>("mpt.option.enable_manual_warm_start");
    enable_optimization_validation =
      node->declare_parameter<bool>("mpt.option.enable_optimization_validation");
    mpt_visualize_sampling_num = node->declare_parameter<int>("mpt.option.visualize_sampling_num");
  }

  {  // common
    num_points = node->declare_parameter<int>("mpt.common.num_points");
    delta_arc_length = node->declare_parameter<double>("mpt.common.delta_arc_length");
  }

  use_acados = node->declare_parameter<bool>("mpt.use_acados");
  refinement_iterations = node->declare_parameter<int>("mpt.option.refinement_iterations", 1);
  fix_ego_kinematic_state =
    node->declare_parameter<bool>("mpt.option.fix_ego_kinematic_state", false);
  solver_max_iterations = node->declare_parameter<int>("mpt.solver.max_iterations", 4000);
  retry_inaccurate_solve = node->declare_parameter<bool>("mpt.solver.retry_inaccurate_solve", false);
  solver_rho_interval = node->declare_parameter<int>("mpt.solver.adaptive_rho_interval", 0);
  solver_initial_rho = node->declare_parameter<double>("mpt.solver.initial_rho", 0.1);
  rcl_interfaces::msg::ParameterDescriptor alpha_descriptor;
  alpha_descriptor.description = "OSQP relaxation factor; objective and constraints are unchanged";
  alpha_descriptor.floating_point_range.emplace_back();
  alpha_descriptor.floating_point_range.back().from_value = std::nextafter(0.0, 1.0);
  alpha_descriptor.floating_point_range.back().to_value = std::nextafter(2.0, 0.0);
  solver_relaxation_alpha = node->declare_parameter<double>(
    "mpt.solver.relaxation_alpha", 1.6, alpha_descriptor);
  if (!std::isfinite(solver_relaxation_alpha) || solver_relaxation_alpha <= 0.0 ||
      solver_relaxation_alpha >= 2.0) {
    throw std::invalid_argument("mpt.solver.relaxation_alpha must be finite and strictly between 0 and 2");
  }
  refine_until_footprint_valid =
    node->declare_parameter<bool>("mpt.option.refine_until_footprint_valid", false);
  optimize_up_to_input_stop =
    node->declare_parameter<bool>("mpt.option.optimize_up_to_input_stop", false);
  anticipate_body_clearance =
    node->declare_parameter<bool>("mpt.option.anticipate_body_clearance", false);
  // Enable/disable the new MPT-style circle road-bound constraints in acados.
  // Default false so we can A/B test behavior safely.
  use_acados_circle_constraints =
    node->declare_parameter<bool>("mpt.use_acados_circle_constraints", false);

  // kinematics
  max_steer_rad = vehicle_info.max_steer_angle_rad;

  // NOTE: By default, optimization_center_offset will be vehicle_info.wheel_base * 0.8
  //       The 0.8 scale is adopted as it performed the best.
  constexpr double default_wheel_base_ratio = 0.8;
  optimization_center_offset = node->declare_parameter<double>(
    "mpt.kinematics.optimization_center_offset",
    vehicle_info.wheel_base_m * default_wheel_base_ratio);

  {  // clearance
    hard_clearance_from_road =
      node->declare_parameter<double>("mpt.clearance.hard_clearance_from_road");
    tracking_clearance_from_road =
      node->declare_parameter<double>("mpt.clearance.tracking_clearance_from_road", 0.0);
    soft_clearance_from_road =
      node->declare_parameter<double>("mpt.clearance.soft_clearance_from_road");
    straight_soft_clearance_from_road = node->declare_parameter<double>(
      "mpt.clearance.straight_soft_clearance_from_road", soft_clearance_from_road);
  }

  {  // weight
    soft_collision_free_weight =
      node->declare_parameter<double>("mpt.weight.soft_collision_free_weight");

    lat_error_weight = node->declare_parameter<double>("mpt.weight.lat_error_weight");
    straight_reference_weight = node->declare_parameter<double>("mpt.weight.straight_reference_weight", 0.0);
    curve_reference_weight = node->declare_parameter<double>("mpt.weight.curve_reference_weight", 0.0);
    yaw_error_weight = node->declare_parameter<double>("mpt.weight.yaw_error_weight");
    yaw_error_rate_weight = node->declare_parameter<double>("mpt.weight.yaw_error_rate_weight");
    steer_input_weight = node->declare_parameter<double>("mpt.weight.steer_input_weight");
    steer_rate_weight = node->declare_parameter<double>("mpt.weight.steer_rate_weight");

    terminal_lat_error_weight =
      node->declare_parameter<double>("mpt.weight.terminal_lat_error_weight");
    terminal_yaw_error_weight =
      node->declare_parameter<double>("mpt.weight.terminal_yaw_error_weight");
    goal_lat_error_weight = node->declare_parameter<double>("mpt.weight.goal_lat_error_weight");
    goal_yaw_error_weight = node->declare_parameter<double>("mpt.weight.goal_yaw_error_weight");
  }

  {  // avoidance
    max_longitudinal_margin_for_bound_violation =
      node->declare_parameter<double>("mpt.avoidance.max_longitudinal_margin_for_bound_violation");
    max_bound_fixing_time = node->declare_parameter<double>("mpt.avoidance.max_bound_fixing_time");
    max_avoidance_cost = node->declare_parameter<double>("mpt.avoidance.max_avoidance_cost");
    avoidance_cost_margin = node->declare_parameter<double>("mpt.avoidance.avoidance_cost_margin");
    avoidance_cost_band_length =
      node->declare_parameter<double>("mpt.avoidance.avoidance_cost_band_length");
    avoidance_cost_decrease_rate =
      node->declare_parameter<double>("mpt.avoidance.avoidance_cost_decrease_rate");
    min_drivable_width = node->declare_parameter<double>("mpt.avoidance.min_drivable_width");
    preserve_input_bounds =
      node->declare_parameter<bool>("mpt.avoidance.preserve_input_bounds", false);

    avoidance_lat_error_weight =
      node->declare_parameter<double>("mpt.avoidance.weight.lat_error_weight");
    avoidance_yaw_error_weight =
      node->declare_parameter<double>("mpt.avoidance.weight.yaw_error_weight");
    avoidance_steer_input_weight =
      node->declare_parameter<double>("mpt.avoidance.weight.steer_input_weight");
  }

  {  // collision free constraints
    l_inf_norm = node->declare_parameter<bool>("mpt.collision_free_constraints.option.l_inf_norm");
    soft_constraint =
      node->declare_parameter<bool>("mpt.collision_free_constraints.option.soft_constraint");
    hard_constraint =
      node->declare_parameter<bool>("mpt.collision_free_constraints.option.hard_constraint");
    hard_footprint_constraint = node->declare_parameter<bool>(
      "mpt.collision_free_constraints.option.hard_footprint_constraint", false);
    if (use_acados && hard_footprint_constraint) {
      throw std::invalid_argument("hard_footprint_constraint requires the OSQP optimizer");
    }
  }

  {  // vehicle_circles
    // NOTE: Vehicle shape for collision free constraints is considered as a set of circles
    vehicle_circles_method =
      node->declare_parameter<std::string>("mpt.collision_free_constraints.vehicle_circles.method");

    // uniform circles
    vehicle_circles_uniform_circle_num = node->declare_parameter<int>(
      "mpt.collision_free_constraints.vehicle_circles.uniform_circle.num");
    vehicle_circles_uniform_circle_radius_ratio = node->declare_parameter<double>(
      "mpt.collision_free_constraints.vehicle_circles.uniform_circle.radius_ratio");

    // bicycle model
    vehicle_circles_bicycle_model_num = node->declare_parameter<int>(
      "mpt.collision_free_constraints.vehicle_circles.bicycle_model.num_for_"
      "calculation");
    vehicle_circles_bicycle_model_rear_radius_ratio = node->declare_parameter<double>(
      "mpt.collision_free_constraints.vehicle_circles."
      "bicycle_model.rear_radius_ratio");
    vehicle_circles_bicycle_model_front_radius_ratio = node->declare_parameter<double>(
      "mpt.collision_free_constraints.vehicle_circles."
      "bicycle_model.front_radius_ratio");

    // fitting uniform circles
    vehicle_circles_fitting_uniform_circle_num = node->declare_parameter<int>(
      "mpt.collision_free_constraints.vehicle_circles.fitting_uniform_circle.num");
  }

  {  // validation
    max_validation_lat_error = node->declare_parameter<double>("mpt.validation.max_lat_error");
    max_validation_yaw_error = node->declare_parameter<double>("mpt.validation.max_yaw_error");
  }
}

void MPTOptimizer::MPTParam::onParam(const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;

  {  // option
    update_param<bool>(parameters, "mpt.option.steer_limit_constraint", steer_limit_constraint);
    update_param<bool>(parameters, "mpt.option.enable_warm_start", enable_warm_start);
    update_param<bool>(parameters, "mpt.option.enable_manual_warm_start", enable_manual_warm_start);
    update_param<bool>(
      parameters, "mpt.option.enable_optimization_validation", enable_optimization_validation);
    update_param<int>(parameters, "mpt.option.visualize_sampling_num", mpt_visualize_sampling_num);
  }

  // common
  update_param<int>(parameters, "mpt.common.num_points", num_points);
  update_param<double>(parameters, "mpt.common.delta_arc_length", delta_arc_length);

  update_param<bool>(parameters, "mpt.use_acados", use_acados);
  update_param<int>(parameters, "mpt.option.refinement_iterations", refinement_iterations);
  update_param<bool>(parameters, "mpt.option.fix_ego_kinematic_state", fix_ego_kinematic_state);
  update_param<int>(parameters, "mpt.solver.max_iterations", solver_max_iterations);
  update_param<bool>(parameters, "mpt.solver.retry_inaccurate_solve", retry_inaccurate_solve);
  update_param<int>(parameters, "mpt.solver.adaptive_rho_interval", solver_rho_interval);
  update_param<double>(parameters, "mpt.solver.initial_rho", solver_initial_rho);
  update_param<double>(parameters, "mpt.solver.relaxation_alpha", solver_relaxation_alpha);
  update_param<bool>(parameters, "mpt.option.refine_until_footprint_valid", refine_until_footprint_valid);
  update_param<bool>(parameters, "mpt.option.optimize_up_to_input_stop", optimize_up_to_input_stop);
  update_param<bool>(parameters, "mpt.option.anticipate_body_clearance", anticipate_body_clearance);
  update_param<bool>(
    parameters, "mpt.use_acados_circle_constraints", use_acados_circle_constraints);

  // kinematics
  update_param<double>(
    parameters, "mpt.kinematics.optimization_center_offset", optimization_center_offset);

  // collision_free_constraints
  update_param<bool>(parameters, "mpt.collision_free_constraints.option.l_inf_norm", l_inf_norm);
  update_param<bool>(
    parameters, "mpt.collision_free_constraints.option.soft_constraint", soft_constraint);
  update_param<bool>(
    parameters, "mpt.collision_free_constraints.option.hard_constraint", hard_constraint);
  update_param<bool>(parameters, "mpt.collision_free_constraints.option.hard_footprint_constraint",
    hard_footprint_constraint);

  {  // vehicle_circles
    update_param<std::string>(
      parameters, "mpt.collision_free_constraints.vehicle_circles.method", vehicle_circles_method);

    // uniform circles
    update_param<int>(
      parameters, "mpt.collision_free_constraints.vehicle_circles.uniform_circle.num",
      vehicle_circles_uniform_circle_num);
    update_param<double>(
      parameters, "mpt.collision_free_constraints.vehicle_circles.uniform_circle.radius_ratio",
      vehicle_circles_uniform_circle_radius_ratio);

    // bicycle model
    update_param<int>(
      parameters,
      "mpt.collision_free_constraints.vehicle_circles.bicycle_model.num_for_calculation",
      vehicle_circles_bicycle_model_num);
    update_param<double>(
      parameters, "mpt.collision_free_constraints.vehicle_circles.bicycle_model.rear_radius_ratio",
      vehicle_circles_bicycle_model_rear_radius_ratio);
    update_param<double>(
      parameters, "mpt.collision_free_constraints.vehicle_circles.bicycle_model.front_radius_ratio",
      vehicle_circles_bicycle_model_front_radius_ratio);

    // fitting uniform circles
    update_param<int>(
      parameters, "mpt.collision_free_constraints.vehicle_circles.fitting_uniform_circle.num",
      vehicle_circles_fitting_uniform_circle_num);
  }

  {  // clearance
    update_param<double>(
      parameters, "mpt.clearance.hard_clearance_from_road", hard_clearance_from_road);
    update_param<double>(
      parameters, "mpt.clearance.tracking_clearance_from_road", tracking_clearance_from_road);
    update_param<double>(
      parameters, "mpt.clearance.soft_clearance_from_road", soft_clearance_from_road);
    update_param<double>(
      parameters, "mpt.clearance.straight_soft_clearance_from_road", straight_soft_clearance_from_road);
  }

  {  // weight
    update_param<double>(
      parameters, "mpt.weight.soft_collision_free_weight", soft_collision_free_weight);

    update_param<double>(parameters, "mpt.weight.lat_error_weight", lat_error_weight);
    update_param<double>(parameters, "mpt.weight.straight_reference_weight", straight_reference_weight);
    update_param<double>(parameters, "mpt.weight.curve_reference_weight", curve_reference_weight);
    update_param<double>(parameters, "mpt.weight.yaw_error_weight", yaw_error_weight);
    update_param<double>(parameters, "mpt.weight.yaw_error_rate_weight", yaw_error_rate_weight);
    update_param<double>(parameters, "mpt.weight.steer_input_weight", steer_input_weight);
    update_param<double>(parameters, "mpt.weight.steer_rate_weight", steer_rate_weight);

    update_param<double>(
      parameters, "mpt.weight.terminal_lat_error_weight", terminal_lat_error_weight);
    update_param<double>(
      parameters, "mpt.weight.terminal_yaw_error_weight", terminal_yaw_error_weight);
    update_param<double>(parameters, "mpt.weight.goal_lat_error_weight", goal_lat_error_weight);
    update_param<double>(parameters, "mpt.weight.goal_yaw_error_weight", goal_yaw_error_weight);
  }

  {  // avoidance
    update_param<double>(
      parameters, "mpt.avoidance.max_longitudinal_margin_for_bound_violation",
      max_longitudinal_margin_for_bound_violation);
    update_param<double>(parameters, "mpt.avoidance.max_bound_fixing_time", max_bound_fixing_time);
    update_param<double>(parameters, "mpt.avoidance.min_drivable_width", min_drivable_width);
    update_param<bool>(parameters, "mpt.avoidance.preserve_input_bounds", preserve_input_bounds);
    update_param<double>(parameters, "mpt.avoidance.max_avoidance_cost", max_avoidance_cost);
    update_param<double>(parameters, "mpt.avoidance.avoidance_cost_margin", avoidance_cost_margin);
    update_param<double>(
      parameters, "mpt.avoidance.avoidance_cost_band_length", avoidance_cost_band_length);
    update_param<double>(
      parameters, "mpt.avoidance.avoidance_cost_decrease_rate", avoidance_cost_decrease_rate);

    update_param<double>(
      parameters, "mpt.avoidance.weight.lat_error_weight", avoidance_lat_error_weight);
    update_param<double>(
      parameters, "mpt.avoidance.weight.yaw_error_weight", avoidance_yaw_error_weight);
    update_param<double>(
      parameters, "mpt.avoidance.weight.steer_input_weight", avoidance_steer_input_weight);
  }

  {  // validation
    update_param<double>(parameters, "mpt.validation.max_lat_error", max_validation_lat_error);
    update_param<double>(parameters, "mpt.validation.max_yaw_error", max_validation_yaw_error);
  }
}

MPTOptimizer::MPTOptimizer(
  rclcpp::Node * node, const bool enable_debug_info, const EgoNearestParam ego_nearest_param,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info,
  const TrajectoryParam & traj_param, const std::shared_ptr<DebugData> debug_data_ptr,
  const std::shared_ptr<autoware_utils::TimeKeeper> time_keeper)
: enable_debug_info_(enable_debug_info),
  ego_nearest_param_(ego_nearest_param),
  vehicle_info_(vehicle_info),
  traj_param_(traj_param),
  debug_data_ptr_(debug_data_ptr),
  time_keeper_(time_keeper),
  logger_(node->get_logger().get_child("mpt_optimizer"))
{
  // initialize mpt param
  mpt_param_ = MPTParam(node, vehicle_info);
  updateVehicleCircles();
  debug_data_ptr_->mpt_visualize_sampling_num = mpt_param_.mpt_visualize_sampling_num;

  // state equation generator
  state_equation_generator_ =
    StateEquationGenerator(vehicle_info_.wheel_base_m, mpt_param_.max_steer_rad, time_keeper_);

  // publisher
  debug_fixed_traj_pub_ = node->create_publisher<Trajectory>("~/debug/mpt_fixed_traj", 1);
  debug_ref_traj_pub_ = node->create_publisher<Trajectory>("~/debug/mpt_ref_traj", 1);
  debug_mpt_traj_pub_ = node->create_publisher<Trajectory>("~/debug/mpt_traj", 1);
  debug_optimised_steering_pub_ =
    node->create_publisher<std_msgs::msg::Float32MultiArray>("~/debug/optimised_steering", 1);

  debug_acados_mpt_traj_pub_ = node->create_publisher<Trajectory>("~/debug/acados_mpt_traj", 1);
  debug_acados_optimised_steering_pub_ = node->create_publisher<std_msgs::msg::Float32MultiArray>(
    "~/debug/acados_optimised_steering", 1);
  debug_optimised_states_pub_ =
    node->create_publisher<std_msgs::msg::Float32MultiArray>("~/debug/optimised_states", 1);
  debug_acados_optimised_states_pub_ =
    node->create_publisher<std_msgs::msg::Float32MultiArray>("~/debug/acados_optimised_states", 1);
  debug_ref_steering_pub_ =
    node->create_publisher<std_msgs::msg::Float32MultiArray>("~/debug/ref_steering", 1);
}

void MPTOptimizer::updateVehicleCircles()
{
  const auto & p = mpt_param_;

  if (p.vehicle_circles_method == "uniform_circle") {
    std::tie(vehicle_circle_radiuses_, vehicle_circle_longitudinal_offsets_) =
      calcVehicleCirclesByUniformCircle(
        vehicle_info_, p.vehicle_circles_uniform_circle_num,
        p.vehicle_circles_uniform_circle_radius_ratio);
  } else if (p.vehicle_circles_method == "bicycle_model") {
    std::tie(vehicle_circle_radiuses_, vehicle_circle_longitudinal_offsets_) =
      calcVehicleCirclesByBicycleModel(
        vehicle_info_, p.vehicle_circles_bicycle_model_num,
        p.vehicle_circles_bicycle_model_rear_radius_ratio,
        p.vehicle_circles_bicycle_model_front_radius_ratio);
  } else if (p.vehicle_circles_method == "fitting_uniform_circle") {
    std::tie(vehicle_circle_radiuses_, vehicle_circle_longitudinal_offsets_) =
      calcVehicleCirclesByFittingUniformCircle(
        vehicle_info_, p.vehicle_circles_fitting_uniform_circle_num);
  } else {
    throw std::invalid_argument("mpt_param_.vehicle_circles_method is invalid.");
  }

  debug_data_ptr_->vehicle_circle_radiuses = vehicle_circle_radiuses_;
  debug_data_ptr_->vehicle_circle_longitudinal_offsets = vehicle_circle_longitudinal_offsets_;
}

void MPTOptimizer::initialize(const bool enable_debug_info, const TrajectoryParam & traj_param)
{
  enable_debug_info_ = enable_debug_info;
  traj_param_ = traj_param;
}

void MPTOptimizer::resetPreviousData()
{
  // A boundary recovery reset must also discard the numerical warm start.
  for (auto & workspace : solver_workspaces_) workspace = SolverWorkspace{};
  prev_ref_points_ptr_ = nullptr;
  prev_optimized_traj_points_ptr_ = nullptr;
  previous_reference_frame_.clear();
  solved_input_stop_pose_.reset();
  tracking_ramp_previous_pose_.reset();
  tracking_ramp_progress_m_ = 0.0;
}

void MPTOptimizer::onParam(const std::vector<rclcpp::Parameter> & parameters)
{
  mpt_param_.onParam(parameters);
  updateVehicleCircles();
  debug_data_ptr_->mpt_visualize_sampling_num = mpt_param_.mpt_visualize_sampling_num;
}
std::optional<std::vector<TrajectoryPoint>> MPTOptimizer::optimizeTrajectory(
  const PlannerData & planner_data)
{
  if ((prev_optimized_traj_points_ptr_ || tracking_ramp_previous_pose_) &&
      previous_reference_frame_ != planner_data.header.frame_id) {
    resetPreviousData();
  }
  previous_reference_frame_ = planner_data.header.frame_id;
  numerical_retry_available_ = mpt_param_.retry_inaccurate_solve && planner_data.ego_vel > 0.1;
  // A stopped prefix can retain a fixed start from the moving approach. Once
  // that input stop is released, those historical equalities can make the
  // longer problem infeasible although the measured stopped pose is feasible.
  // Re-anchor only this stopped release; ordinary moving plans keep continuity.
  const auto saved_ref = prev_ref_points_ptr_;
  const auto saved_trajectory = prev_optimized_traj_points_ptr_;
  const auto saved_ramp_pose = tracking_ramp_previous_pose_;
  const double saved_ramp_progress = tracking_ramp_progress_m_;
  bool stopped_input_release = false;
  if (solved_input_stop_pose_ && saved_trajectory &&
      std::isfinite(planner_data.ego_vel) && std::abs(planner_data.ego_vel) <= 0.05) {
    const auto index = trajectory_utils::findEgoIndex(
      planner_data.traj_points, *solved_input_stop_pose_, ego_nearest_param_);
    const double stop_ahead = autoware::motion_utils::calcSignedArcLength(
      planner_data.traj_points, planner_data.ego_pose.position,
      solved_input_stop_pose_->position);
    stopped_input_release = stop_ahead >= -0.5 && stop_ahead <= 2.0 &&
      planner_data.traj_points[index].longitudinal_velocity_mps > 1e-6;
  }
  if (stopped_input_release) {
    prev_ref_points_ptr_.reset();
    prev_optimized_traj_points_ptr_.reset();
    for (auto & workspace : solver_workspaces_) workspace = SolverWorkspace{};
    tracking_ramp_previous_pose_.reset();
    tracking_ramp_progress_m_ = 0.0;
    RCLCPP_INFO(logger_, "Released input stop: solve from the measured stopped pose");
  }
  if (tracking_ramp_previous_pose_ && planner_data.ego_vel > 0.1) {
    const double travelled = autoware::motion_utils::calcSignedArcLength(
      planner_data.traj_points, tracking_ramp_previous_pose_->position,
      planner_data.ego_pose.position);
    if (std::isfinite(travelled) && travelled >= 0.0 &&
        travelled <= vehicle_info_.vehicle_length_m) {
      tracking_ramp_progress_m_ = std::min(
        vehicle_info_.vehicle_length_m, tracking_ramp_progress_m_ + travelled);
    } else {
      // A discontinuous/reversed reference cannot inherit the transition.
      tracking_ramp_progress_m_ = 0.0;
    }
  }
  tracking_ramp_previous_pose_ = planner_data.ego_pose;
  auto iteration_data = planner_data;
  std::optional<geometry_msgs::msg::Pose> input_stop_pose;
  if (mpt_param_.optimize_up_to_input_stop && !mpt_param_.use_acados) {
    const auto ego = trajectory_utils::findEgoIndex(
      iteration_data.traj_points, planner_data.ego_pose, ego_nearest_param_);
    for (size_t i = std::max(size_t{1}, ego); i < iteration_data.traj_points.size(); ++i) {
      if (std::abs(iteration_data.traj_points[i].longitudinal_velocity_mps) > 1e-6) continue;
      // A current input stop is an executable horizon. Do not require the body
      // to pass a later, temporarily occupied corridor before reaching that stop.
      // Keep all road/object bounds and the downstream temporal collision checks.
      const double ahead = autoware::motion_utils::calcSignedArcLength(
        iteration_data.traj_points, planner_data.ego_pose.position,
        iteration_data.traj_points[i].pose.position);
      const double available = mpt_param_.num_points * mpt_param_.delta_arc_length -
        traj_param_.output_backward_traj_length - 2.0 * mpt_param_.delta_arc_length;
      if (ahead < available) {
        input_stop_pose = iteration_data.traj_points[i].pose;
        // An immediate stop is a velocity constraint, not a command to remove
        // the controller's forward geometry. Ending exactly at the measured
        // axle puts the endpoint behind a moving vehicle by publication time.
        // Retain at least two forward kinematic samples, with the original
        // zero velocities and all current body/boundary constraints intact.
        size_t geometry_end = i;
        const double minimum_forward = 2.0 * mpt_param_.delta_arc_length;
        while (geometry_end + 1 < iteration_data.traj_points.size() &&
               autoware::motion_utils::calcSignedArcLength(
                 iteration_data.traj_points, planner_data.ego_pose.position,
                 iteration_data.traj_points[geometry_end].pose.position) < minimum_forward) {
          ++geometry_end;
        }
        iteration_data.traj_points.resize(geometry_end + 1);
      }
      break;
    }
  }
  centering_ref_points_.clear();
  terminal_reference_pose_.reset();
  continuity_pose_ = planner_data.ego_pose;
  if (mpt_param_.fix_ego_kinematic_state && prev_optimized_traj_points_ptr_ &&
      prev_optimized_traj_points_ptr_->size() >= 2) {
    // Keep the controller's existing reference at the current arc position.
    // Replacing it with measured pose on every cycle erases tracking error and
    // lets a steering overshoot drag the planned path toward the road boundary.
    const auto & previous = *prev_optimized_traj_points_ptr_;
    const autoware::interpolation::SplineInterpolationPoints2d previous_spline(previous);
    const auto nearest =
      trajectory_utils::findEgoIndex(previous, planner_data.ego_pose, ego_nearest_param_);
    const auto [s, lateral] = previous_spline.projectPointOntoSpline(
      planner_data.ego_pose.position.x, planner_data.ego_pose.position.y,
      previous_spline.getAccumulatedLength(nearest));
    (void)lateral;
    if (std::isfinite(s)) {
      continuity_pose_ = previous_spline.getSplineInterpolatedPose(0, s);
      // The optimized state heading is not identical to a new spline's
      // derivative through its sampled positions. Feeding that derivative
      // back into the equality constraint accumulates heading error even
      // while the vehicle is stationary. Interpolate the stored state instead.
      size_t segment = 0;
      while (segment + 2 < previous.size() &&
             previous_spline.getAccumulatedLength(segment + 1) < s) {
        ++segment;
      }
      const double s0 = previous_spline.getAccumulatedLength(segment);
      const double s1 = previous_spline.getAccumulatedLength(segment + 1);
      const double ratio = std::clamp((s - s0) / std::max(1e-6, s1 - s0), 0.0, 1.0);
      const double yaw0 = tf2::getYaw(previous.at(segment).pose.orientation);
      const double yaw1 = tf2::getYaw(previous.at(segment + 1).pose.orientation);
      const double delta = std::atan2(std::sin(yaw1 - yaw0), std::cos(yaw1 - yaw0));
      continuity_pose_.orientation =
        autoware_utils::create_quaternion_from_yaw(yaw0 + ratio * delta);
    }
  }
  std::optional<std::vector<TrajectoryPoint>> result;
  const auto finish = [&]() {
    // A failed replacement cannot release the stop at the end of the last
    // solved geometry. Clear it only after a new longer problem is solved.
    if (result) {
      solved_input_stop_pose_ = input_stop_pose;
    } else if (stopped_input_release) {
      // A failed fresh solve must retain the previous stopping geometry. Do
      // not fall back to an unoptimized input or refresh its validity timer.
      prev_ref_points_ptr_ = saved_ref;
      prev_optimized_traj_points_ptr_ = saved_trajectory;
      tracking_ramp_previous_pose_ = saved_ramp_pose;
      tracking_ramp_progress_m_ = saved_ramp_progress;
    }
    return result;
  };
  const int count = mpt_param_.use_acados ? 1 : std::clamp(mpt_param_.refinement_iterations, 1, 4);
  for (int iteration = 0; iteration < count; ++iteration) {
    refinement_index_ = static_cast<size_t>(iteration);
    if (count > 1) {
      // Preserve the previous path's fixed start in world coordinates. Scalar
      // lateral/yaw deviations from an older reference frame cannot be reused
      // after the reference is refined. The realized poses have zero deviation
      // in this replacement reference, so the existing fixed-point logic can
      // retain continuity without applying the old displacement a second time.
      prev_ref_points_ptr_ = prev_optimized_traj_points_ptr_
        ? std::make_shared<std::vector<ReferencePoint>>(
            trajectory_utils::convertToReferencePoints(*prev_optimized_traj_points_ptr_))
        : nullptr;
    }
    auto candidate = optimizeTrajectoryOnce(iteration_data);
    if (!candidate) return finish();
    result = candidate;
    if (mpt_param_.refine_until_footprint_valid && mpt_param_.hard_footprint_constraint) {
      // Refinements repair the linearized footprint approximation. Once both
      // the solved states and their published sampling pass the exact polygon
      // check, another linearization is unnecessary. Bounds and the lane-centre
      // objective were already included in this solve. Keep the node's final
      // checks, including the extension to the input path, on every publication.
      autoware_utils::ScopedTimeTrack check("checkRefinementFootprint", *time_keeper_);
      const auto inside = [&](const std::vector<TrajectoryPoint> & points) {
        if (points.size() < 2) return false;
        const size_t begin = trajectory_utils::findEgoIndex(
          points, planner_data.ego_pose, ego_nearest_param_);
        for (size_t i = begin; i < points.size(); ++i) {
          if (geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
              points[i].pose, planner_data.left_bound, planner_data.right_bound,
              vehicle_info_, true)) return false;
        }
        return true;
      };
      if (inside(*candidate) && inside(trajectory_utils::resampleOptimizedTrajectoryPoints(
          *candidate, traj_param_.output_delta_arc_length))) return finish();
    }
    iteration_data.traj_points = *candidate;
  }
  return finish();
}

std::optional<std::vector<TrajectoryPoint>> MPTOptimizer::optimizeTrajectoryOnce(
  const PlannerData & planner_data)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const auto & p = planner_data;
  const auto & traj_points = p.traj_points;

  // 1. calculate reference points
  auto [ref_points, ref_points_spline] = calcReferencePoints(planner_data, traj_points);
  if (ref_points.size() < 2) {
    RCLCPP_INFO_EXPRESSION(
      logger_, enable_debug_info_, "return std::nullopt since ref_points size is less than 2.");
    return std::nullopt;
  }
  // Keep the original reference for every sequential refinement. Otherwise
  // a displaced candidate becomes the new zero-error target on the next pass.
  if (centering_ref_points_.empty()) {
    centering_ref_points_ = ref_points;
    if (geometry_utils::isSamePoint(ref_points.back(), traj_points.back())) {
      // Preserve the input endpoint across sequential linearizations. A solved
      // candidate must not become a replacement zero-error stopping target.
      terminal_reference_pose_ = traj_points.back().pose;
    }
  }

  // 2. calculate B and W matrices where x = B u + W
  const auto mpt_mat = state_equation_generator_.calcMatrix(ref_points);

  // 3. calculate Q and R matrices where J(x, u) = x^t Q x + u^t R u
  const auto val_mat = calcValueMatrix(ref_points, traj_points);

  // 4. get objective matrix
  const auto obj_mat = calcObjectiveMatrix(mpt_mat, val_mat, ref_points);

  // 5. get constraints matrix
  const auto const_mat = calcConstraintMatrix(mpt_mat, ref_points, planner_data);

  // 6. optimize steer angles
  const auto optimized_variables = calcOptimizedSteerAngles(ref_points, obj_mat, const_mat);
  if (!optimized_variables && !mpt_param_.use_acados) {
    RCLCPP_WARN(logger_, "return std::nullopt since could not solve qp");

    return std::nullopt;
  }

  // 7. convert to points with validation
  std::optional<std::vector<TrajectoryPoint>> mpt_traj_points =
    optimized_variables ? calcMPTPoints(ref_points, *optimized_variables, mpt_mat) : std::nullopt;
  if (!mpt_traj_points && !mpt_param_.use_acados) {
    RCLCPP_WARN(logger_, "return std::nullopt since lateral or yaw error is too large.");
    return std::nullopt;
  }

  if (enable_debug_info_ && mpt_traj_points) {
    const auto idx = trajectory_utils::findEgoIndex(ref_points, p.ego_pose, ego_nearest_param_);
    const auto & ref = ref_points.at(idx);
    const auto & state = ref.optimized_kinematic_state;
    double max_violation = 0.0;
    for (size_t c = 0; c < vehicle_circle_radiuses_.size(); ++c) {
      const double beta = ref.beta.at(c);
      const double x = vehicle_circle_longitudinal_offsets_.at(c);
      const double prediction =
        std::cos(beta) * (state.lat + x * state.yaw) + x * std::sin(beta);
      const double offset = vehicle_info_.vehicle_width_m / 2.0 - vehicle_circle_radiuses_.at(c);
      max_violation = std::max({max_violation,
        prediction - ref.bounds_on_constraints.at(c).upper_bound - offset,
        ref.bounds_on_constraints.at(c).lower_bound - offset - prediction});
    }
    RCLCPP_INFO(logger_, "MPT ego idx=%zu lat=%.4f yaw=%.4f circle_violation=%.4f",
      idx, state.lat, state.yaw, max_violation);
  }
  std::optional<std::vector<TrajectoryPoint>> output_trajectory = mpt_traj_points;

  if (mpt_param_.use_acados) {
    ref_points_spline.updateCurvatureSpline();

    if (optimized_variables) {
      const size_t D_x = state_equation_generator_.getDimX();
      const size_t D_u = state_equation_generator_.getDimU();
      const size_t N_ref = ref_points.size();
      const size_t N_x = N_ref * D_x;
      const size_t N_u = (N_ref - 1) * D_u;
      const auto & optimized_states = optimized_variables->segment(0, N_x);
      const auto & optimized_steering = optimized_variables->segment(N_x, N_u);
      publishOptimizedSteering(optimized_steering);
      publishOptimizedStates(optimized_states, N_ref);
    }

    // 8. run acados mpt (optional)
    std::optional<std::vector<TrajectoryPoint>> acados_traj_points;
    AcadosSolution acados_result;

    time_keeper_->start_track("runAcadosMPT");
    acados_result = runAcadosMPT(ref_points, ref_points_spline, p.ego_pose);
    time_keeper_->end_track("runAcadosMPT");

    acados_traj_points = convertAcadosSolutionToTrajectory(ref_points, acados_result);

    if (!acados_traj_points) {
      RCLCPP_WARN(logger_, "Failed to convert Acados solution to trajectory");
      return std::nullopt;
    }

    updateDebugDataAndPublishAcadosSteering(acados_result, ref_points, *acados_traj_points);

    // 9.b. publish acados trajectory for debug
    publishAcadosTrajectory(*acados_traj_points, p.header);

    publishAcadosStates(acados_result);

    publishReferenceTrajectory(ref_points, p.header);

    publishReferenceSteeringAngles(ref_points_spline);

    output_trajectory = std::move(acados_traj_points);
  }

  if (mpt_traj_points) {
    // 9.a. publish trajectories for debug
    publishDebugTrajectories(p.header, ref_points, *mpt_traj_points);
  } else {
    publishDebugTrajectories(p.header, ref_points, std::vector<TrajectoryPoint>());
  }

  debug_data_ptr_->ref_points = ref_points;
  prev_ref_points_ptr_ = std::make_shared<std::vector<ReferencePoint>>(ref_points);
  prev_optimized_traj_points_ptr_ =
    mpt_traj_points ? std::make_shared<std::vector<TrajectoryPoint>>(std::move(*mpt_traj_points))
                    : nullptr;

  return output_trajectory;
}

std::optional<std::vector<TrajectoryPoint>> MPTOptimizer::getPrevOptimizedTrajectoryPoints() const
{
  if (prev_optimized_traj_points_ptr_) {
    return *prev_optimized_traj_points_ptr_;
  }
  return std::nullopt;
}

void MPTOptimizer::publishOptimizedSteering(const Eigen::VectorXd & optimized_variables) const
{
  std_msgs::msg::Float32MultiArray msg;
  msg.layout.dim.push_back(std_msgs::msg::MultiArrayDimension());
  msg.layout.dim[0].size = optimized_variables.size();
  msg.layout.dim[0].stride = optimized_variables.size();

  for (size_t i = 0; i < static_cast<size_t>(optimized_variables.size()); ++i) {
    msg.data.push_back(static_cast<float>(optimized_variables(i)));
  }

  debug_optimised_steering_pub_->publish(msg);
}

void MPTOptimizer::publishOptimizedStates(const Eigen::VectorXd & states, const size_t N) const
{
  std_msgs::msg::Float32MultiArray msg;
  // Format as flat array: [eY_0, ePsi_0, eY_1, ePsi_1, ..., eY_N-1, ePsi_N-1]
  for (size_t i = 0; i < N; ++i) {
    msg.data.push_back(static_cast<float>(states(2 * i)));      // eY
    msg.data.push_back(static_cast<float>(states(2 * i + 1)));  // ePsi
  }
  debug_optimised_states_pub_->publish(msg);
}

void MPTOptimizer::updateDebugDataAndPublishAcadosSteering(
  const AcadosSolution & acados_result, const std::vector<ReferencePoint> & ref_points,
  const std::vector<TrajectoryPoint> & acados_traj_points)
{
  // Publish optimized steering (convert Acados controls to Eigen vector)
  Eigen::VectorXd steering_angles(acados_result.utraj.size());
  for (size_t i = 0; i < acados_result.utraj.size(); ++i) {
    steering_angles(i) = acados_result.utraj[i][0];  // Extract delta (steering)
  }

  debug_data_ptr_->ref_points = ref_points;
  prev_ref_points_ptr_ = std::make_shared<std::vector<ReferencePoint>>(ref_points);
  prev_optimized_traj_points_ptr_ =
    std::make_shared<std::vector<TrajectoryPoint>>(acados_traj_points);

  std_msgs::msg::Float32MultiArray acados_steering_msg;
  for (const auto & delta : acados_result.utraj) {
    acados_steering_msg.data.push_back(static_cast<float>(delta[0]));
  }

  debug_acados_optimised_steering_pub_->publish(acados_steering_msg);
}

void MPTOptimizer::publishAcadosTrajectory(
  const std::vector<TrajectoryPoint> & acados_traj_points,
  const std_msgs::msg::Header & header) const
{
  // Publish acados trajectory to separate topic for comparison
  const auto acados_traj = autoware::motion_utils::convertToTrajectory(acados_traj_points, header);
  debug_acados_mpt_traj_pub_->publish(acados_traj);
}

void MPTOptimizer::publishAcadosStates(const AcadosSolution & acados_result) const
{
  // Publish acados states
  const auto acados_states = acados_result.xtraj;
  const size_t N_acados = CURVILINEAR_BICYCLE_MODEL_SPATIAL_N;
  std_msgs::msg::Float32MultiArray acados_states_msg;
  for (size_t i = 0; i < N_acados; ++i) {
    acados_states_msg.data.push_back(static_cast<float>(acados_states[i][0]));  // eY
    acados_states_msg.data.push_back(static_cast<float>(acados_states[i][1]));  // ePsi
  }
  debug_acados_optimised_states_pub_->publish(acados_states_msg);
}

void MPTOptimizer::publishReferenceTrajectory(
  const std::vector<ReferencePoint> & ref_points, const std_msgs::msg::Header & header) const
{
  // Publish reference trajectory for comparison
  const auto ref_traj = autoware::motion_utils::convertToTrajectory(
    trajectory_utils::convertToTrajectoryPoints(ref_points), header);
  debug_ref_traj_pub_->publish(ref_traj);
}

void MPTOptimizer::publishReferenceSteeringAngles(
  const autoware::interpolation::SplineInterpolationPoints2d & ref_points_spline) const
{
  // Publish reference trajectory steering angles (from curvature)
  // Sample at 0.1m intervals for finer granularity
  std_msgs::msg::Float32MultiArray ref_steering_msg;
  constexpr double sampling_interval = 0.1;  // 0.1m sampling interval

  if (ref_points_spline.getSize() > 1) {
    // Get total arc length
    const double total_s = ref_points_spline.getAccumulatedLength(ref_points_spline.getSize() - 1);

    // Sample at 0.1m intervals along the trajectory
    size_t current_segment = 0;
    for (double s = 0.0; s <= total_s; s += sampling_interval) {
      // Clamp s to valid range [0, total_s]
      const double clamped_s = std::min(s, total_s);

      // Find which segment this s belongs to (optimize by starting from current segment)
      for (size_t i = current_segment; i < ref_points_spline.getSize() - 1; ++i) {
        const double segment_start = ref_points_spline.getAccumulatedLength(i);
        const double segment_end = (i + 1 < ref_points_spline.getSize() - 1)
                                     ? ref_points_spline.getAccumulatedLength(i + 1)
                                     : total_s;

        if (clamped_s >= segment_start && clamped_s <= segment_end) {
          current_segment = i;
          // Calculate offset within the segment
          const double s_offset = clamped_s - segment_start;

          // Get curvature at this point (function handles clamping internally)
          const double curvature = ref_points_spline.getSplineInterpolatedCurvature(i, s_offset);
          const double ref_steer_angle = std::atan2(vehicle_info_.wheel_base_m * curvature, 1.0);
          ref_steering_msg.data.push_back(static_cast<float>(ref_steer_angle));
          break;
        }
      }

      // Stop if we've reached the end
      if (clamped_s >= total_s - 1e-9) {
        break;
      }
    }
  }
  debug_ref_steering_pub_->publish(ref_steering_msg);
}

geometry_msgs::msg::Point getCorner(const geometry_msgs::msg::Pose & ego_pose, double dx, double dy)
{
  // Convert quaternion to roll, pitch, yaw
  tf2::Quaternion q(
    ego_pose.orientation.x, ego_pose.orientation.y, ego_pose.orientation.z, ego_pose.orientation.w);

  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  geometry_msgs::msg::Point p;
  p.x = ego_pose.position.x + dx * cos_yaw - dy * sin_yaw;
  p.y = ego_pose.position.y + dx * sin_yaw + dy * cos_yaw;
  p.z = ego_pose.position.z;
  return p;
}

// Build parameter vector and initial state x0 from the request. If a parameter-size mismatch
// is detected, this will set skipSolve=true and populate the response with empty results.
std::array<double, NP> MPTOptimizer::buildParameters(
  const std::vector<double> & knots, const std::vector<double> & curvatures) const
{
  RCLCPP_DEBUG(logger_, "sizes: knots=%zu curvatures=%zu", knots.size(), curvatures.size());

  // Build parameters vector similar to Python
  std::array<double, NP> parameters;
  parameters.fill(0.0);
  double s_interp = 0.0;
  size_t idx = 0;

  // 1. s_interp
  parameters[idx++] = s_interp;

  // 2. knots
  for (double v : knots) {
    parameters[idx++] = v;
  }

  // 3. Compute cubic spline coefficients from curvatures
  // Fit a cubic spline to (knots, curvatures) and extract the 4×(N-1) coefficients

  autoware::interpolation::SplineInterpolation spline(knots, curvatures);
  const Eigen::VectorXd coeffs_eigen = spline.getCoefficients();
  const std::vector<double> clothoid_coeffs_flat(
    coeffs_eigen.data(), coeffs_eigen.data() + coeffs_eigen.size());

  for (double v : clothoid_coeffs_flat) {
    parameters[idx++] = v;
  }

  const double lf = vehicle_info_.wheel_base_m;

  parameters[idx++] = lf;
  parameters[idx++] = 0.0;

  // Ensure the circle-constraint tail of p is filled deterministically.
  // Layout: [... base ... | cos_beta[0..NH-1] | sin_beta[0..NH-1] | lon_offset[0..NH-1]]
  const size_t cos_beta_offset = NP - 3 * NH;
  const size_t sin_beta_offset = NP - 2 * NH;
  const size_t lon_offset_offset = NP - 1 * NH;
  for (size_t i = 0; i < NH; ++i) {
    parameters[cos_beta_offset + i] = 1.0;
    parameters[sin_beta_offset + i] = 0.0;
    parameters[lon_offset_offset + i] = (i < vehicle_circle_longitudinal_offsets_.size())
                                          ? vehicle_circle_longitudinal_offsets_.at(i)
                                          : 0.0;
  }

  return parameters;
}

void MPTOptimizer::setParametersToSolver(
  const std::array<double, NP> & parameters, const std::vector<ReferencePoint> & ref_points,
  const double s0)
{
  const double sref = mpt_param_.num_points * mpt_param_.delta_arc_length;

  for (size_t stage = 0; stage < N; ++stage) {
    std::array<double, NP> params_copy = parameters;
    double s_interp =
      (sref > 0.0) ? s0 + sref * (static_cast<double>(stage) / static_cast<double>(N)) : 0.0;
    params_copy[0] = s_interp;

    // Slowly introduce ref_points[*].beta and bounds_on_constraints to the acados interface:
    // - Build per-stage arrays and hand them to AcadosInterface, which writes cos/sin(beta) into p
    // and sets lh/uh.
    std::array<double, NH> beta_arr{};
    std::array<double, NH> lh{};
    std::array<double, NH> uh{};
    beta_arr.fill(0.0);
    lh.fill(-1.0e9);
    uh.fill(1.0e9);

    // If disabled, leave beta=0 and lh/uh wide so constraints are effectively off.
    if (!mpt_param_.use_acados_circle_constraints) {
      acados_interface_.applyCircleConstraintsToParams(
        static_cast<int>(stage), params_copy, beta_arr, lh, uh);

      acados_interface_.setParameters(stage, params_copy);

      continue;
    }

    const size_t ref_idx = std::min(stage, ref_points.size() > 0 ? ref_points.size() - 1 : 0UL);
    for (size_t l_idx = 0; l_idx < NH; ++l_idx) {
      // beta
      if (ref_points.at(ref_idx).beta.size() > l_idx) {
        beta_arr[l_idx] = ref_points.at(ref_idx).beta.at(l_idx);
      }

      // bounds (directly from bounds_on_constraints, with the same offset logic as
      // extractBounds())
      if (
        ref_points.at(ref_idx).bounds_on_constraints.size() > l_idx &&
        vehicle_circle_radiuses_.size() > l_idx) {
        const double bounds_offset =
          vehicle_info_.vehicle_width_m / 2.0 - vehicle_circle_radiuses_.at(l_idx);
        const double lh_tight =
          ref_points.at(ref_idx).bounds_on_constraints.at(l_idx).lower_bound - bounds_offset;
        const double uh_tight =
          ref_points.at(ref_idx).bounds_on_constraints.at(l_idx).upper_bound + bounds_offset;

        // With soft constraints enabled in acados (slacks), keep tight bounds and
        // scale the slack penalty via gamma. This avoids "capping" eY while remaining feasible.
        lh[l_idx] = lh_tight;
        uh[l_idx] = uh_tight;
      }
    }

    acados_interface_.applyCircleConstraintsToParams(
      static_cast<int>(stage), params_copy, beta_arr, lh, uh);

    // Soft constraints use fixed weights set during MPC generation
    acados_interface_.setParameters(stage, params_copy);
  }
}

std::optional<std::vector<TrajectoryPoint>> MPTOptimizer::convertAcadosSolutionToTrajectory(
  std::vector<ReferencePoint> & ref_points, const AcadosSolution & acados_solution) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // Check if solution is valid
  // Status 0-3: Success/warnings (accepted)
  // Status 4: QP MINSTEP error, but may still have good residuals - accept it
  // Status >4: Actual errors (rejected)
  if (acados_solution.status > 4) {
    RCLCPP_WARN(logger_, "Acados solver returned error status: %d", acados_solution.status);
    return std::nullopt;
  }
  if (acados_solution.status == 4) {
    // Status 4 (QP MINSTEP) - log warning but accept since residuals are often good
    RCLCPP_WARN(
      logger_, "Acados solver returned QP MINSTEP (status 4), but accepting solution. Info: %s",
      acados_solution.info.c_str());
  } else if (acados_solution.status > 0) {
    RCLCPP_DEBUG(logger_, "Acados solver returned status: %d", acados_solution.status);
  }

  // The Acados state vector contains:
  // x[0] = eY (lateral error)
  // x[1] = eψ (yaw/heading error)

  // The control vector contains:
  // u[0] = delta (steering angle)

  const size_t & N_ref = ref_points.size();

  std::vector<TrajectoryPoint> traj_points;
  traj_points.reserve(N_ref);

  for (size_t i = 0; i < N_ref; ++i) {
    auto & ref_point = ref_points.at(i);
    const auto & state = acados_solution.xtraj[i];

    // Extract lateral and yaw errors from Acados state
    const double lat_error = state[0];  // eY
    const double yaw_error = state[1];  // eψ

    // Validate optimization result
    if (mpt_param_.enable_optimization_validation) {
      if (
        mpt_param_.max_validation_lat_error < std::abs(lat_error) ||
        mpt_param_.max_validation_yaw_error < std::abs(yaw_error)) {
        RCLCPP_WARN(
          logger_, "Acados solution validation failed at index %zu: lat_error=%.3f, yaw_error=%.3f",
          i, lat_error, yaw_error);
        return std::nullopt;
      }
    }

    // Store optimization result
    ref_point.optimized_kinematic_state = KinematicState{lat_error, yaw_error};

    // Store steering input (last state has no control)
    if (i == N_ref - 1) {
      ref_point.optimized_input = 0.0;
    } else {
      ref_point.optimized_input = acados_solution.utraj[i][0];
    }

    // Create trajectory point with updated pose and velocity
    TrajectoryPoint traj_point;
    traj_point.pose = ref_point.offsetDeviation(lat_error, yaw_error);
    traj_point.longitudinal_velocity_mps = static_cast<float>(ref_point.longitudinal_velocity_mps);

    traj_points.push_back(traj_point);
  }

  return traj_points;
}

AcadosSolution MPTOptimizer::runAcadosMPT(
  const std::vector<ReferencePoint> & ref_points,
  autoware::interpolation::SplineInterpolationPoints2d & ref_points_spline,
  const geometry_msgs::msg::Pose & ego_pose)
{
  // Get spline coefficients for curvature only
  const auto & knots = ref_points_spline.getSplineKnots();
  const auto & curvatures = ref_points_spline.getSplineInterpolatedCurvatures();

  const auto [s_ego, e_y_ego] =
    ref_points_spline.projectPointOntoSpline(ego_pose.position.x, ego_pose.position.y);

  const double ego_yaw = tf2::getYaw(ego_pose.orientation);
  const double ref_yaw = ref_points_spline.getSplineInterpolatedYaw(0, s_ego);
  const double e_psi_ego = ego_yaw - ref_yaw;

  // Convert arrays to vectors for buildParameters
  std::vector<double> knots_vec(knots.begin(), knots.end());
  std::vector<double> curvatures_vec(curvatures.begin(), curvatures.end());

  size_t n_segments = knots.size() - 1;

  size_t target_n_knots = CURVILINEAR_BICYCLE_MODEL_SPATIAL_N;
  size_t target_segments = target_n_knots - 1;

  // Adjust sizes if necessary (simple strategy: extend last values)
  if (n_segments < target_segments) {
    ref_points_spline.extendLinearlyForward(target_n_knots, mpt_param_.delta_arc_length);

    const auto & knots_new = ref_points_spline.getSplineKnots();
    const auto & curvatures_new = ref_points_spline.getSplineInterpolatedCurvatures();
    knots_vec.assign(knots_new.begin(), knots_new.end());
    curvatures_vec.assign(curvatures_new.begin(), curvatures_new.end());
  } else if (n_segments > target_segments) {
    ref_points_spline.resize(target_n_knots);

    const auto & knots_new = ref_points_spline.getSplineKnots();
    const auto & curvatures_new = ref_points_spline.getSplineInterpolatedCurvatures();

    knots_vec.assign(knots_new.begin(), knots_new.end());
    curvatures_vec.assign(curvatures_new.begin(), curvatures_new.end());
  }

  std::array<double, NX> x0;
  x0[0] = e_y_ego;
  x0[1] = e_psi_ego;

  std::array<double, NP> parameters = buildParameters(knots_vec, curvatures_vec);

  setParametersToSolver(parameters, ref_points, s_ego);

  AcadosSolution acados_solution = acados_interface_.getControl(x0);

  return acados_solution;
}

std::pair<std::vector<ReferencePoint>, autoware::interpolation::SplineInterpolationPoints2d>
MPTOptimizer::calcReferencePoints(
  const PlannerData & planner_data, const std::vector<TrajectoryPoint> & smoothed_points)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const auto & p = planner_data;

  const double forward_traj_length = mpt_param_.num_points * mpt_param_.delta_arc_length;
  const double backward_traj_length = traj_param_.output_backward_traj_length;

  // 1. resample and convert smoothed points type from trajectory points to reference points
  time_keeper_->start_track("resampleReferencePoints");
  std::vector<ReferencePoint> ref_points = [&]() {
    const auto resampled_smoothed_points =
      trajectory_utils::resampleTrajectoryPointsWithoutStopPoint(
        smoothed_points, mpt_param_.delta_arc_length);
    return trajectory_utils::convertToReferencePoints(resampled_smoothed_points);
  }();
  time_keeper_->end_track("resampleReferencePoints");

  // 2. crop forward and backward with margin, and calculate spline interpolation
  // NOTE: Margin is added to calculate orientation, curvature, etc precisely.
  //       Start point may change. Spline calculation is required.
  constexpr double tmp_margin = 10.0;
  size_t ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(ref_points, p.ego_pose, ego_nearest_param_);
  ref_points = autoware::motion_utils::cropPoints(
    ref_points, p.ego_pose.position, ego_seg_idx, forward_traj_length + tmp_margin,
    backward_traj_length + tmp_margin);

  // remove repeated points
  ref_points = trajectory_utils::sanitizePoints(ref_points);
  autoware::interpolation::SplineInterpolationPoints2d ref_points_spline(ref_points);
  ego_seg_idx = trajectory_utils::findEgoSegmentIndex(ref_points, p.ego_pose, ego_nearest_param_);

  // 3. calculate orientation and curvature
  updateOrientation(ref_points, ref_points_spline);
  updateCurvature(ref_points, ref_points_spline);

  // 4. crop backward
  // NOTE: Start point may change; spline is refreshed after updateFixedPoint (step 5).
  ref_points = autoware::motion_utils::cropPoints(
    ref_points, p.ego_pose.position, ego_seg_idx, forward_traj_length + tmp_margin,
    backward_traj_length);
  ego_seg_idx = trajectory_utils::findEgoSegmentIndex(ref_points, p.ego_pose, ego_nearest_param_);

  // 5. update fixed points, and resample
  // NOTE: This must be after backward cropping.
  //       New start point may be added and resampled. Spline is rebuilt on ref_points below.
  updateFixedPoint(ref_points);
  ref_points = trajectory_utils::sanitizePoints(ref_points);
  ref_points_spline = autoware::interpolation::SplineInterpolationPoints2d(ref_points);

  if (mpt_param_.fix_ego_kinematic_state && !mpt_param_.use_acados) {
    // Retain the previous path at the current rear-axle arc position; history
    // alone begins too far behind to prevent a boundary change moving the
    // reference underneath the bus. Cold starts use measured pose.
    const auto & anchor_pose = continuity_pose_;
    auto ego_index =
      trajectory_utils::findEgoIndex(ref_points, anchor_pose, ego_nearest_param_);
    // A nearest 1 m sample can be half a metre ahead of the rear axle. Fixing
    // the measured heading there leaves the actual axle between two different
    // headings, which is especially significant for a long bus in a bend.
    const auto [ego_s, projected_lat] = ref_points_spline.projectPointOntoSpline(
      anchor_pose.position.x, anchor_pose.position.y,
      ref_points_spline.getAccumulatedLength(ego_index));
    (void)projected_lat;
    if (std::isfinite(ego_s) && ego_s > 0.0 &&
        ego_s < ref_points_spline.getAccumulatedLength(ref_points.size() - 1)) {
      ReferencePoint projected;
      projected.pose = ref_points_spline.getSplineInterpolatedPose(0, ego_s);
      projected.curvature = ref_points_spline.getSplineInterpolatedCurvature(0, ego_s);
      projected.longitudinal_velocity_mps = ref_points.at(ego_index).longitudinal_velocity_mps;
      if (std::abs(ego_s - ref_points_spline.getAccumulatedLength(ego_index)) < 0.05 &&
          !ref_points.at(ego_index).fixed_kinematic_state) {
        ref_points.at(ego_index) = projected;
      } else {
        ego_index = 0;
        while (ego_index < ref_points.size() &&
               ref_points_spline.getAccumulatedLength(ego_index) < ego_s) {
          ++ego_index;
        }
        ref_points.insert(ref_points.begin() + ego_index, projected);
      }
      ref_points_spline = autoware::interpolation::SplineInterpolationPoints2d(ref_points);
    }
    auto & ego_ref = ref_points.at(ego_index);
    const double yaw = tf2::getYaw(ego_ref.pose.orientation);
    const double dx = anchor_pose.position.x - ego_ref.pose.position.x;
    const double dy = anchor_pose.position.y - ego_ref.pose.position.y;
    const double yaw_error = tf2::getYaw(anchor_pose.orientation) - yaw;
    ego_ref.fixed_kinematic_state = KinematicState{
      -std::sin(yaw) * dx + std::cos(yaw) * dy,
      std::atan2(std::sin(yaw_error), std::cos(yaw_error))};
  }

  // 6. update bounds
  // NOTE: After this, resample must not be called since bounds are not interpolated.
  updateBounds(ref_points, p.left_bound, p.right_bound, p.ego_pose, p.ego_vel);
  updateVehicleBounds(ref_points, ref_points_spline, p.left_bound, p.right_bound);

  // 7. update delta arc length
  updateDeltaArcLength(ref_points);

  // 8. update extra information (alpha and beta)
  // NOTE: This must be after calculation of bounds and delta arc length
  updateExtraPoints(ref_points);

  // 9. crop forward — pre-acados used resize(); acados path uses cropForwardPoints
  if (mpt_param_.use_acados) {
    ego_seg_idx = trajectory_utils::findEgoSegmentIndex(ref_points, p.ego_pose, ego_nearest_param_);
    ref_points = autoware::motion_utils::cropForwardPoints(
      ref_points, p.ego_pose.position, ego_seg_idx, forward_traj_length);

    if (ref_points.size() < 2) {
      return std::make_pair(ref_points, autoware::interpolation::SplineInterpolationPoints2d{});
    }

    // Must rebuild spline after forward crop; returning the pre-crop spline breaks
    // projectPointOntoSpline / yaw / curvature when ego or the window jumps.
    ref_points_spline = autoware::interpolation::SplineInterpolationPoints2d(ref_points);
    updateOrientation(ref_points, ref_points_spline);
    updateCurvature(ref_points, ref_points_spline);

    return std::make_pair(ref_points, ref_points_spline);
  }

  if (static_cast<size_t>(mpt_param_.num_points) < ref_points.size()) {
    ref_points.resize(mpt_param_.num_points);
  }

  ref_points_spline = autoware::interpolation::SplineInterpolationPoints2d(ref_points);
  return std::make_pair(ref_points, ref_points_spline);
}

void MPTOptimizer::updateOrientation(
  std::vector<ReferencePoint> & ref_points,
  const autoware::interpolation::SplineInterpolationPoints2d & ref_points_spline) const
{
  const auto yaw_vec = ref_points_spline.getSplineInterpolatedYaws();
  for (size_t i = 0; i < ref_points.size(); ++i) {
    ref_points.at(i).pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw_vec.at(i));
  }
}

void MPTOptimizer::updateCurvature(
  std::vector<ReferencePoint> & ref_points,
  const autoware::interpolation::SplineInterpolationPoints2d & ref_points_spline) const
{
  const auto curvature_vec = ref_points_spline.getSplineInterpolatedCurvatures();
  for (size_t i = 0; i < ref_points.size(); ++i) {
    ref_points.at(i).curvature = curvature_vec.at(i);
  }
}

void MPTOptimizer::updateFixedPoint(std::vector<ReferencePoint> & ref_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // Current-arc anchoring already fixes the controller reference's position
  // and heading. Historical world poses can belong to a different cropped
  // reference after a junction leaves the backward window. Constraining both
  // that old frame and the current state overdetermines the spatial model or
  // forces a large-angle detour behind ego. Preserve the current-arc anchor
  // below in calcReferencePoints; use historical anchoring only for the legacy
  // mode without that explicit current-state constraint.
  if (mpt_param_.fix_ego_kinematic_state) {
    return;
  }

  if (!prev_ref_points_ptr_) {
    // no fixed point
    return;
  }

  // replace the front pose and curvature with previous reference points
  const auto idx = trajectory_utils::updateFrontPointForFix(
    ref_points, *prev_ref_points_ptr_, mpt_param_.delta_arc_length, ego_nearest_param_);

  // NOTE: memorize front point to be fixed before resampling
  const auto front_point = ref_points.front();

  if (idx && *idx != 0) {
    // In order to fix the front "orientation" defined by two front points, insert the previous
    // fixed point.
    ref_points.insert(ref_points.begin(), prev_ref_points_ptr_->at(static_cast<int>(*idx) - 1));

    // resample to make ref_points' interval constant.
    // NOTE: Only pose, velocity and curvature will be interpolated.
    ref_points = trajectory_utils::resampleReferencePoints(ref_points, mpt_param_.delta_arc_length);

    // update pose which is previous one, and fixed kinematic state
    // NOTE: There may be a lateral error between the previous and input points.
    //       Therefore, the pose for fix should not be resampled.
    const auto & prev_ref_front_point = prev_ref_points_ptr_->at(*idx);
    const auto & prev_ref_prev_front_point = prev_ref_points_ptr_->at(static_cast<int>(*idx) - 1);

    ref_points.front().pose = prev_ref_prev_front_point.pose;
    ref_points.front().fixed_kinematic_state = prev_ref_prev_front_point.optimized_kinematic_state;
    ref_points.at(1).pose = prev_ref_front_point.pose;
    ref_points.at(1).fixed_kinematic_state = prev_ref_front_point.optimized_kinematic_state;
  } else {
    // resample to make ref_points' interval constant.
    // NOTE: Only pose, velocity and curvature will be interpolated.
    ref_points = trajectory_utils::resampleReferencePoints(ref_points, mpt_param_.delta_arc_length);

    ref_points.front().pose = front_point.pose;
    ref_points.front().curvature = front_point.curvature;
    ref_points.front().fixed_kinematic_state = front_point.optimized_kinematic_state;
  }
}

void MPTOptimizer::updateDeltaArcLength(std::vector<ReferencePoint> & ref_points) const
{
  for (size_t i = 0; i < ref_points.size(); i++) {
    ref_points.at(i).delta_arc_length =
      (i == ref_points.size() - 1)
        ? 0.0
        : autoware_utils::calc_distance2d(ref_points.at(i + 1), ref_points.at(i));
  }
}

void MPTOptimizer::updateExtraPoints(std::vector<ReferencePoint> & ref_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // alpha
  for (size_t i = 0; i < ref_points.size(); ++i) {
    const auto front_wheel_pos =
      trajectory_utils::getNearestPosition(ref_points, i, vehicle_info_.wheel_base_m);

    const bool are_too_close_points =
      autoware_utils::calc_distance2d(front_wheel_pos, ref_points.at(i).pose.position) < 1e-03;
    const auto front_wheel_yaw =
      are_too_close_points
        ? ref_points.at(i).getYaw()
        : autoware_utils::calc_azimuth_angle(ref_points.at(i).pose.position, front_wheel_pos);
    ref_points.at(i).alpha =
      autoware_utils::normalize_radian(front_wheel_yaw - ref_points.at(i).getYaw());
  }

  {  // avoidance
    // calculate one-step avoidance const
    for (size_t i = 0; i < ref_points.size(); ++i) {
      const auto normalized_avoidance_cost = calcNormalizedAvoidanceCost(ref_points.at(i));
      if (normalized_avoidance_cost) {
        const int max_length_idx =
          std::floor(mpt_param_.avoidance_cost_band_length / mpt_param_.delta_arc_length);
        for (int j = -max_length_idx; j <= max_length_idx; ++j) {
          const int k = i + j;
          if (0 <= k && k < static_cast<int>(ref_points.size())) {
            ref_points.at(k).normalized_avoidance_cost = *normalized_avoidance_cost;
          }
        }
      }
    }

    /*
    // update avoidance cost between longitudinally close obstacles
    constexpr double max_longitudinal_length_to_fill_drivable_area = 50;
    const int edge_fill_index = std::ceil(max_longitudinal_length_to_fill_drivable_area /
    mpt_param_.delta_arc_length / 2); const auto copied_ref_points = ref_points; for (size_t i = 0;
    i < ref_points.size(); ++i) { const double base_normalized_avoidance_cost =
    ref_points.at(i).normalized_avoidance_cost; for (int j = -edge_fill_index; j <= edge_fill_index;
    ++j) { const int k = i + j; if (k < 0 || ref_points.size() - 1 <= k) { continue;
        }
        ref_points.at(i).normalized_avoidance_cost =
    std::max(ref_points.at(i).normalized_avoidance_cost,
    copied_ref_points.at(k).normalized_avoidance_cost);
      }
    }
    */

    // update spread avoidance cost
    for (int i = 0; i < static_cast<int>(ref_points.size()); ++i) {
      const double base_normalized_avoidance_cost = ref_points.at(i).normalized_avoidance_cost;
      if (0 < base_normalized_avoidance_cost) {
        const int edge_decrease_idx = std::floor(
          ref_points.at(i).normalized_avoidance_cost / mpt_param_.avoidance_cost_decrease_rate);
        for (int j = -edge_decrease_idx; j <= edge_decrease_idx; ++j) {
          const int k = i + j;
          if (0 <= k && k < static_cast<int>(ref_points.size())) {
            const double normalized_avoidance_cost = std::max(
              base_normalized_avoidance_cost -
                std::abs(j) * mpt_param_.avoidance_cost_decrease_rate,
              ref_points.at(k).normalized_avoidance_cost);
            ref_points.at(k).normalized_avoidance_cost =
              std::clamp(normalized_avoidance_cost, 0.0, 1.0);
          }
        }
      }
    }

    // take over previous avoidance cost
    const double max_dist_threshold = mpt_param_.delta_arc_length / 2.0;
    if (prev_ref_points_ptr_ && !prev_ref_points_ptr_->empty()) {
      for (int i = 0; i < static_cast<int>(ref_points.size()); ++i) {
        const size_t prev_idx = trajectory_utils::findEgoIndex(
          *prev_ref_points_ptr_, autoware_utils::get_pose(ref_points.at(i)), ego_nearest_param_);

        const double dist_to_prev =
          autoware_utils::calc_distance2d(ref_points.at(i), prev_ref_points_ptr_->at(prev_idx));
        if (max_dist_threshold < dist_to_prev) {
          continue;
        }

        ref_points.at(i).normalized_avoidance_cost = std::max(
          prev_ref_points_ptr_->at(prev_idx).normalized_avoidance_cost,
          ref_points.at(i).normalized_avoidance_cost);
      }
    }
  }
}

void MPTOptimizer::updateBounds(
  std::vector<ReferencePoint> & ref_points,
  const std::vector<geometry_msgs::msg::Point> & left_bound,
  const std::vector<geometry_msgs::msg::Point> & right_bound,
  const geometry_msgs::msg::Pose & ego_pose, const double ego_vel) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // Include the complete bus length on both sides of each reference point so
  // a straight/curve transition cannot reduce clearance under the vehicle.
  const size_t curvature_window = static_cast<size_t>(std::ceil(
    vehicle_info_.vehicle_length_m / mpt_param_.delta_arc_length));

  // calculate distance to left/right bound on each reference point
  // NOTE: Reference points is sometimes not fully covered by the drivable area.
  //       In some edge cases like U-turn, the wrong bound may be found. To avoid finding the wrong
  //       bound, some beginning bounds are copied from the following one.
  const size_t min_ref_point_index = std::min(
    static_cast<size_t>(std::ceil(1.0 / mpt_param_.delta_arc_length)), ref_points.size() - 1);
  for (size_t i = 0; i < ref_points.size(); ++i) {
    double nearby_curvature = 0.0;
    for (size_t j = i > curvature_window ? i - curvature_window : 0;
         j < std::min(ref_points.size(), i + curvature_window + 1); ++j) {
      nearby_curvature = std::max(nearby_curvature, std::abs(ref_points.at(j).curvature));
    }
    const double soft_road_clearance = roadClearance(
      nearby_curvature, mpt_param_.straight_soft_clearance_from_road,
      mpt_param_.soft_clearance_from_road) + vehicle_info_.vehicle_width_m / 2.0;
    const auto ref_point_for_bound_search = ref_points.at(std::max(min_ref_point_index, i));
    const double dist_to_left_bound = calcLateralDistToBounds(
      ref_point_for_bound_search.pose, left_bound, soft_road_clearance, true);
    const double dist_to_right_bound = calcLateralDistToBounds(
      ref_point_for_bound_search.pose, right_bound, soft_road_clearance, false);
    ref_points.at(i).bounds = Bounds{dist_to_right_bound, dist_to_left_bound};
    if (mpt_param_.hard_footprint_constraint) {
      // Keep the physical road/object envelope mandatory while the extra
      // clearance remains a preference. Never widen the supplied corridor.
      const double half_width = vehicle_info_.vehicle_width_m / 2.0 +
        std::max(0.0, mpt_param_.hard_clearance_from_road);
      ref_points.at(i).footprint_bounds = Bounds{
        calcLateralDistToBounds(ref_point_for_bound_search.pose, right_bound, half_width, false),
        calcLateralDistToBounds(ref_point_for_bound_search.pose, left_bound, half_width, true)};
    }
  }

  // keep vehicle width + margin
  // NOTE: The drivable area's width is sometimes narrower than the vehicle width which means
  // infeasible to run especially when obstacles are extracted from the drivable area.
  //       In this case, the drivable area's width is forced to be wider.
  // BPP can supply a verified multi-lane corridor for a wide vehicle. Widening
  // its bounds again inside MPT can admit a curb-crossing solution that the
  // final footprint check correctly stops. Preserve that corridor when asked.
  if (!mpt_param_.preserve_input_bounds) {
    keepMinimumBoundsWidth(ref_points);
  }

  // extend violated bounds, where the input path is outside the drivable area
  ref_points = extendViolatedBounds(ref_points);

  // keep previous boundary's width around ego to avoid sudden steering
  avoidSuddenSteering(ref_points, ego_pose, ego_vel);

  /*
  // TODO(murooka) deal with filling data between obstacles
  // fill between obstacles
  constexpr double max_longitudinal_length_to_fill_drivable_area = 20;
  const int edge_fill_index = std::ceil(max_longitudinal_length_to_fill_drivable_area /
  mpt_param_.delta_arc_length / 2); for (int i = 0; i < ref_points.size(); ++i) { for (int j =
  -edge_fill_index; j <= edge_fill_index; ++j) { const int k = i + j; if (k < 0 || ref_points.size()
  - 1 <= k) { continue;
      }

      const auto normalized_avoidance_cost = calcNormalizedAvoidanceCost(ref_points.at(k));
      if (normalized_avoidance_cost) {
      }
    }
  }
  */
  return;
}

void MPTOptimizer::keepMinimumBoundsWidth(std::vector<ReferencePoint> & ref_points) const
{
  // calculate drivable area width considering the curvature
  std::vector<double> min_dynamic_drivable_width_vec;
  for (int i = 0; i < static_cast<int>(ref_points.size()); ++i) {
    double curvature = std::abs(ref_points.at(i).curvature);
    if (i != static_cast<int>(ref_points.size()) - 1) {
      curvature = std::max(curvature, std::abs(ref_points.at(i + 1).curvature));
    }
    if (i != 0) {
      curvature = std::max(curvature, std::abs(ref_points.at(i - 1).curvature));
    }

    const double max_longitudinal_length = std::max(
      std::abs(vehicle_info_.max_longitudinal_offset_m),
      std::abs(vehicle_info_.min_longitudinal_offset_m));
    const double turning_radius = 1.0 / curvature;
    const double additional_drivable_width_by_curvature =
      std::hypot(max_longitudinal_length, turning_radius + vehicle_info_.vehicle_width_m / 2.0) -
      turning_radius - vehicle_info_.vehicle_width_m / 2.0;
    min_dynamic_drivable_width_vec.push_back(
      mpt_param_.min_drivable_width + additional_drivable_width_by_curvature);
  }

  // 1. calculate start and end sections which are out of bounds
  std::vector<std::pair<size_t, size_t>> out_of_upper_bound_sections;
  std::vector<std::pair<size_t, size_t>> out_of_lower_bound_sections;
  std::optional<size_t> out_of_upper_bound_start_idx = std::nullopt;
  std::optional<size_t> out_of_lower_bound_start_idx = std::nullopt;
  for (size_t i = 0; i < ref_points.size(); ++i) {
    const auto & b = ref_points.at(i).bounds;

    // const double drivable_width = b.upper_bound - b.lower_bound;
    // const bool is_infeasible_to_drive = drivable_width < min_dynamic_drivable_width

    // NOTE: The following condition should be uncommented to see obstacles outside the path.
    //       However, on a narrow road, the ego may go outside the road border with this condition.
    //       Currently, we cannot distinguish obstacles and road border
    if (/*is_infeasible_to_drive ||*/ b.upper_bound < 0.0) {  // out of upper bound
      if (!out_of_upper_bound_start_idx) {
        out_of_upper_bound_start_idx = i;
      }
    } else {
      if (out_of_upper_bound_start_idx) {
        out_of_upper_bound_sections.push_back({*out_of_upper_bound_start_idx, i - 1});
        out_of_upper_bound_start_idx = std::nullopt;
      }
    }
    if (/*is_infeasible_to_drive ||*/ 0.0 < b.lower_bound) {  // out of lower bound
      if (!out_of_lower_bound_start_idx) {
        out_of_lower_bound_start_idx = i;
      }
    } else {
      if (out_of_lower_bound_start_idx) {
        out_of_lower_bound_sections.push_back({*out_of_lower_bound_start_idx, i - 1});
        out_of_lower_bound_start_idx = std::nullopt;
      }
    }
  }
  if (out_of_upper_bound_start_idx) {
    out_of_upper_bound_sections.push_back({*out_of_upper_bound_start_idx, ref_points.size() - 1});
  }
  if (out_of_lower_bound_start_idx) {
    out_of_lower_bound_sections.push_back({*out_of_lower_bound_start_idx, ref_points.size() - 1});
  }

  auto original_ref_points = ref_points;
  const auto is_inside_sections = [&](const size_t target_idx, const auto & sections) {
    for (const auto & section : sections) {
      if (section.first <= target_idx && target_idx <= section.second) {
        return true;
      }
    }
    return false;
  };

  // lower bound
  for (const auto & out_of_lower_bound_section : out_of_lower_bound_sections) {
    std::optional<size_t> upper_bound_start_idx = std::nullopt;
    std::optional<size_t> upper_bound_end_idx = std::nullopt;
    for (size_t p_idx = out_of_lower_bound_section.first;
         p_idx <= out_of_lower_bound_section.second; ++p_idx) {
      const bool is_out_of_upper_bound = is_inside_sections(p_idx, out_of_upper_bound_sections);

      const auto & original_b = original_ref_points.at(p_idx).bounds;
      auto & b = ref_points.at(p_idx).bounds;
      if (is_out_of_upper_bound) {
        if (!upper_bound_start_idx) {
          upper_bound_start_idx = p_idx;
        }
        upper_bound_end_idx = p_idx;

        // It seems both bounds are cut out. Widen the bounds towards the both side.
        const double center_dist_to_bounds =
          (original_b.upper_bound + original_b.lower_bound) / 2.0;
        b.upper_bound = std::max(
          b.upper_bound, center_dist_to_bounds + min_dynamic_drivable_width_vec.at(p_idx) / 2.0);
        b.lower_bound = std::min(
          b.lower_bound, center_dist_to_bounds - min_dynamic_drivable_width_vec.at(p_idx) / 2.0);
        continue;
      }
      // Only the Lower bound is cut out. Widen the bounds towards the lower bound since cut out too
      // much.
      b.lower_bound =
        std::min(b.lower_bound, original_b.upper_bound - min_dynamic_drivable_width_vec.at(p_idx));
    }
    // extend longitudinal if it overlaps out_of_upper_bound_sections
    if (upper_bound_start_idx) {
      for (size_t p_idx = out_of_lower_bound_section.first; p_idx < *upper_bound_start_idx;
           ++p_idx) {
        auto & b = ref_points.at(p_idx).bounds;
        b.lower_bound =
          std::min(b.lower_bound, ref_points.at(*upper_bound_start_idx).bounds.lower_bound);
      }
    }
    if (upper_bound_end_idx) {
      for (size_t p_idx = *upper_bound_end_idx + 1; p_idx <= out_of_lower_bound_section.second;
           ++p_idx) {
        auto & b = ref_points.at(p_idx).bounds;
        b.lower_bound =
          std::min(b.lower_bound, ref_points.at(*upper_bound_end_idx).bounds.lower_bound);
      }
    }
  }

  // upper bound
  for (const auto & out_of_upper_bound_section : out_of_upper_bound_sections) {
    std::optional<size_t> lower_bound_start_idx = std::nullopt;
    std::optional<size_t> lower_bound_end_idx = std::nullopt;
    for (size_t p_idx = out_of_upper_bound_section.first;
         p_idx <= out_of_upper_bound_section.second; ++p_idx) {
      const bool is_out_of_lower_bound = is_inside_sections(p_idx, out_of_lower_bound_sections);

      const auto & original_b = original_ref_points.at(p_idx).bounds;
      auto & b = ref_points.at(p_idx).bounds;
      if (is_out_of_lower_bound) {
        if (!lower_bound_start_idx) {
          lower_bound_start_idx = p_idx;
        }
        lower_bound_end_idx = p_idx;

        // It seems both bounds are cut out. Widen the bounds towards the both side.
        const double center_dist_to_bounds =
          (original_b.upper_bound + original_b.lower_bound) / 2.0;
        b.upper_bound = std::max(
          b.upper_bound, center_dist_to_bounds + min_dynamic_drivable_width_vec.at(p_idx) / 2.0);
        b.lower_bound = std::min(
          b.lower_bound, center_dist_to_bounds - min_dynamic_drivable_width_vec.at(p_idx) / 2.0);
        continue;
      }
      // Only the Upper bound is cut out. Widen the bounds towards the upper bound since cut out too
      // much.
      b.upper_bound =
        std::max(b.upper_bound, original_b.lower_bound + min_dynamic_drivable_width_vec.at(p_idx));
    }
    // extend longitudinal if it overlaps out_of_lower_bound_sections
    if (lower_bound_start_idx) {
      for (size_t p_idx = out_of_upper_bound_section.first; p_idx < *lower_bound_start_idx;
           ++p_idx) {
        auto & b = ref_points.at(p_idx).bounds;
        b.upper_bound =
          std::max(b.upper_bound, ref_points.at(*lower_bound_start_idx).bounds.upper_bound);
      }
    }
    if (lower_bound_end_idx) {
      for (size_t p_idx = *lower_bound_end_idx + 1; p_idx <= out_of_upper_bound_section.second;
           ++p_idx) {
        auto & b = ref_points.at(p_idx).bounds;
        b.upper_bound =
          std::max(b.upper_bound, ref_points.at(*lower_bound_end_idx).bounds.upper_bound);
      }
    }
  }
}

std::vector<ReferencePoint> MPTOptimizer::extendViolatedBounds(
  const std::vector<ReferencePoint> & ref_points) const
{
  auto extended_ref_points = ref_points;
  const int max_length_idx = std::floor(
    mpt_param_.max_longitudinal_margin_for_bound_violation / mpt_param_.delta_arc_length);
  for (int i = 0; i < static_cast<int>(ref_points.size()) - 1; ++i) {
    // before violation
    if (
      ref_points.at(i).bounds.lower_bound <= 0.0 &&
      0.0 <= ref_points.at(i + 1).bounds.lower_bound) {
      for (int j = 0; j <= max_length_idx; ++j) {
        const int k = std::clamp(i - j, 0, static_cast<int>(ref_points.size()) - 1);
        extended_ref_points.at(k).bounds.lower_bound = ref_points.at(i + 1).bounds.lower_bound;
      }
    }

    if (
      0.0 <= ref_points.at(i).bounds.upper_bound &&
      ref_points.at(i + 1).bounds.upper_bound <= 0.0) {
      for (int j = 0; j <= max_length_idx; ++j) {
        const int k = std::clamp(i - j, 0, static_cast<int>(ref_points.size()) - 1);
        extended_ref_points.at(k).bounds.upper_bound = ref_points.at(i + 1).bounds.upper_bound;
      }
    }

    // after violation
    if (0 <= ref_points.at(i).bounds.lower_bound && ref_points.at(i + 1).bounds.lower_bound <= 0) {
      for (int j = 0; j <= max_length_idx; ++j) {
        const int k = std::clamp(i + j, 0, static_cast<int>(ref_points.size()) - 1);
        extended_ref_points.at(k).bounds.lower_bound = ref_points.at(i).bounds.lower_bound;
      }
    }

    if (
      ref_points.at(i).bounds.upper_bound <= 0.0 &&
      0.0 <= ref_points.at(i + 1).bounds.upper_bound) {
      for (int j = 0; j <= max_length_idx; ++j) {
        const int k = std::clamp(i + j, 0, static_cast<int>(ref_points.size()) - 1);
        extended_ref_points.at(k).bounds.upper_bound = ref_points.at(i).bounds.upper_bound;
      }
    }
  }

  return extended_ref_points;
}

void MPTOptimizer::avoidSuddenSteering(
  std::vector<ReferencePoint> & ref_points, const geometry_msgs::msg::Pose & ego_pose,
  const double ego_vel) const
{
  if (!prev_ref_points_ptr_ || mpt_param_.refinement_iterations > 1) {
    // Bounds are measured in the current reference frame. Recompute them when
    // using world-coordinate fixed points for sequential refinements.
    return;
  }
  const size_t prev_ego_idx = trajectory_utils::findEgoIndex(
    *prev_ref_points_ptr_, autoware_utils::get_pose(ref_points.front()), ego_nearest_param_);

  const double max_bound_fixing_length = ego_vel * mpt_param_.max_bound_fixing_time;
  const int max_bound_fixing_idx =
    std::floor(max_bound_fixing_length / mpt_param_.delta_arc_length);

  const size_t ego_idx = trajectory_utils::findEgoIndex(ref_points, ego_pose, ego_nearest_param_);
  const size_t max_fixed_bound_idx =
    std::min(ego_idx + static_cast<size_t>(max_bound_fixing_idx), ref_points.size());

  for (size_t i = 0; i < max_fixed_bound_idx; ++i) {
    const size_t prev_idx = std::min(
      prev_ego_idx + i, static_cast<size_t>(static_cast<int>(prev_ref_points_ptr_->size()) - 1));
    const auto & prev_bounds = prev_ref_points_ptr_->at(prev_idx).bounds;

    ref_points.at(i).bounds.upper_bound = prev_bounds.upper_bound;
    ref_points.at(i).bounds.lower_bound = prev_bounds.lower_bound;
  }
}

void MPTOptimizer::updateVehicleBounds(
  std::vector<ReferencePoint> & ref_points,
  const autoware::interpolation::SplineInterpolationPoints2d & ref_points_spline,
  const std::vector<geometry_msgs::msg::Point> & left_bound,
  const std::vector<geometry_msgs::msg::Point> & right_bound) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  for (size_t p_idx = 0; p_idx < ref_points.size(); ++p_idx) {
    const auto & ref_point = ref_points.at(p_idx);
    // NOTE: This clear is required.
    // It seems they sometimes already have previous values.
    ref_points.at(p_idx).bounds_on_constraints.clear();
    ref_points.at(p_idx).footprint_bounds_on_constraints.clear();
    ref_points.at(p_idx).footprint_beta.clear();
    ref_points.at(p_idx).pose_on_constraints.clear();
    ref_points.at(p_idx).beta.clear();

    auto longitudinal_offsets = vehicle_circle_longitudinal_offsets_;
    if (mpt_param_.hard_footprint_constraint) {
      const auto body_offsets = physicalBodyOffsets(vehicle_info_);
      longitudinal_offsets.insert(longitudinal_offsets.end(), body_offsets.begin(), body_offsets.end());
    }
    for (size_t offset_index = 0; offset_index < longitudinal_offsets.size(); ++offset_index) {
      const double lon_offset = longitudinal_offsets[offset_index];
      const bool footprint_only = offset_index >= vehicle_circle_longitudinal_offsets_.size();
      auto collision_check_pose =
        ref_points_spline.getSplineInterpolatedPose(p_idx, lon_offset);
      const double collision_check_s = ref_points_spline.getAccumulatedLength(p_idx) + lon_offset;
      const double last_s = ref_points_spline.getAccumulatedLength(ref_points.size() - 1);
      const bool beyond_reference = collision_check_s < 0.0 || collision_check_s > last_s;
      if (footprint_only && beyond_reference) {
        // A stop ends the rear-axle trajectory, not the physical vehicle.
        // Interpolating its last sampled bound would ignore narrowing under
        // the front overhang. Extend only the boundary-query frame along the
        // endpoint tangent; no executable trajectory or road bound is extended.
        const auto & endpoint = collision_check_s < 0.0 ? ref_points.front() : ref_points.back();
        const double offset = collision_check_s < 0.0 ? collision_check_s : collision_check_s - last_s;
        collision_check_pose = autoware_utils::calc_offset_pose(endpoint.pose, offset, 0.0, 0.0);
      }
      const double collision_check_yaw = tf2::getYaw(collision_check_pose.orientation);

      // calculate beta
      const double beta = ref_point.getYaw() - collision_check_yaw;
      if (footprint_only) ref_points.at(p_idx).footprint_beta.push_back(beta);
      else ref_points.at(p_idx).beta.push_back(beta);

      // calculate vehicle_bounds_pose
      const double tmp_yaw = std::atan2(
        collision_check_pose.position.y - ref_point.pose.position.y,
        collision_check_pose.position.x - ref_point.pose.position.x);
      const double offset_y = -autoware_utils::calc_distance2d(ref_point, collision_check_pose) *
                              std::sin(tmp_yaw - collision_check_yaw);

      const auto vehicle_bounds_pose =
        autoware_utils::calc_offset_pose(collision_check_pose, 0.0, offset_y, 0.0);

      // interpolate bounds
      const auto interpolate_bounds = [&](const bool footprint_only) {
        const double collision_check_s = ref_points_spline.getAccumulatedLength(p_idx) + lon_offset;
        const size_t collision_check_idx = ref_points_spline.getOffsetIndex(p_idx, lon_offset);

        const size_t prev_idx = std::clamp(
          collision_check_idx == 0 ? 0 : collision_check_idx - 1, static_cast<size_t>(0),
          static_cast<size_t>(ref_points_spline.getSize() - 2));
        const size_t next_idx = prev_idx + 1;

        const auto & prev_bounds = footprint_only
          ? ref_points.at(prev_idx).footprint_bounds : ref_points.at(prev_idx).bounds;
        const auto & next_bounds = footprint_only
          ? ref_points.at(next_idx).footprint_bounds : ref_points.at(next_idx).bounds;

        const double prev_s = ref_points_spline.getAccumulatedLength(prev_idx);
        const double next_s = ref_points_spline.getAccumulatedLength(next_idx);

        const double ratio = std::clamp((collision_check_s - prev_s) / (next_s - prev_s), 0.0, 1.0);

        auto bounds = Bounds::lerp(prev_bounds, next_bounds, ratio);
        bounds.translate(offset_y);
        return bounds;
      };

      if (footprint_only) {
        if (beyond_reference) {
          const double half_width = vehicle_info_.vehicle_width_m / 2.0 +
            std::max(0.0, mpt_param_.hard_clearance_from_road);
          ref_points.at(p_idx).footprint_bounds_on_constraints.push_back(Bounds{
            calcLateralDistToBounds(vehicle_bounds_pose, right_bound, half_width, false),
            calcLateralDistToBounds(vehicle_bounds_pose, left_bound, half_width, true)});
        } else {
          ref_points.at(p_idx).footprint_bounds_on_constraints.push_back(interpolate_bounds(true));
        }
      } else {
        ref_points.at(p_idx).bounds_on_constraints.push_back(interpolate_bounds(false));
        ref_points.at(p_idx).pose_on_constraints.push_back(vehicle_bounds_pose);
      }
    }
  }
}

// cost function: J = x' Q x + u' R u
MPTOptimizer::ValueMatrix MPTOptimizer::calcValueMatrix(
  const std::vector<ReferencePoint> & ref_points,
  [[maybe_unused]] const std::vector<TrajectoryPoint> & traj_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const size_t D_x = state_equation_generator_.getDimX();
  const size_t D_u = state_equation_generator_.getDimU();

  const size_t N_ref = ref_points.size();
  const size_t N_x = N_ref * D_x;
  const size_t N_u = (N_ref - 1) * D_u;

  const bool is_goal_contained = terminal_reference_pose_.has_value();

  // update Q
  std::vector<Eigen::Triplet<double>> Q_triplet_vec;
  for (size_t i = 0; i < N_ref; ++i) {
    const auto adaptive_error_weight = [&]() -> std::array<double, 2> {
      // for terminal point
      if (i == N_ref - 1) {
        if (is_goal_contained) {
          return {mpt_param_.goal_lat_error_weight, mpt_param_.goal_yaw_error_weight};
        }
        return {mpt_param_.terminal_lat_error_weight, mpt_param_.terminal_yaw_error_weight};
      }
      // for avoidance
      if (0 < ref_points.at(i).normalized_avoidance_cost) {
        const double lat_error_weight = autoware::interpolation::lerp(
          mpt_param_.lat_error_weight, mpt_param_.avoidance_lat_error_weight,
          ref_points.at(i).normalized_avoidance_cost);
        const double yaw_error_weight = autoware::interpolation::lerp(
          mpt_param_.yaw_error_weight, mpt_param_.avoidance_yaw_error_weight,
          ref_points.at(i).normalized_avoidance_cost);
        return {lat_error_weight, yaw_error_weight};
      }
      // normal case
      return {mpt_param_.lat_error_weight, mpt_param_.yaw_error_weight};
    }();

    const double adaptive_lat_error_weight = adaptive_error_weight.at(0);
    const double adaptive_yaw_error_weight = adaptive_error_weight.at(1);

    Q_triplet_vec.push_back(Eigen::Triplet<double>(i * D_x, i * D_x, adaptive_lat_error_weight));
    Q_triplet_vec.push_back(
      Eigen::Triplet<double>(i * D_x + 1, i * D_x + 1, adaptive_yaw_error_weight));
  }
  Eigen::SparseMatrix<double> Q_sparse_mat(N_x, N_x);
  Q_sparse_mat.setFromTriplets(Q_triplet_vec.begin(), Q_triplet_vec.end());

  // update R
  std::vector<Eigen::Triplet<double>> R_triplet_vec;
  for (size_t i = 0; i < N_ref - 1; ++i) {
    const double adaptive_steer_weight = autoware::interpolation::lerp(
      mpt_param_.steer_input_weight, mpt_param_.avoidance_steer_input_weight,
      ref_points.at(i).normalized_avoidance_cost);
    R_triplet_vec.push_back(Eigen::Triplet<double>(D_u * i, D_u * i, adaptive_steer_weight));
  }
  Eigen::SparseMatrix<double> R_sparse_mat(N_u, N_u);
  addSteerWeightR(R_triplet_vec, ref_points);

  R_sparse_mat.setFromTriplets(R_triplet_vec.begin(), R_triplet_vec.end());

  return ValueMatrix{Q_sparse_mat, R_sparse_mat};
}

MPTOptimizer::ObjectiveMatrix MPTOptimizer::calcObjectiveMatrix(
  [[maybe_unused]] const StateEquationGenerator::Matrix & mpt_mat, const ValueMatrix & val_mat,
  const std::vector<ReferencePoint> & ref_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const size_t D_x = state_equation_generator_.getDimX();
  const size_t D_u = state_equation_generator_.getDimU();

  const size_t N_ref = ref_points.size();
  const size_t N_slack = getNumberOfSlackVariables();

  const size_t N_x = N_ref * D_x;
  const size_t N_u = (N_ref - 1) * D_u;
  const size_t N_s = N_ref * N_slack;

  const size_t N_v = N_x + N_u + N_s;

  // generate T matrix and vector to shift optimization center
  // NOTE: Z is defined as time-series vector of shifted deviation
  //       error where Z = sparse_T_mat * X + T_vec
  time_keeper_->start_track("objectiveMatrix_Tmatrix");
  std::vector<Eigen::Triplet<double>> triplet_T_vec;
  Eigen::VectorXd T_vec = Eigen::VectorXd::Zero(N_x);
  const double offset = mpt_param_.optimization_center_offset;
  for (size_t i = 0; i < N_ref; ++i) {
    if (i + 1 == N_ref && terminal_reference_pose_) {
      // Service/route goals specify base_link (rear axle), not the shifted
      // optimization center. Keep the original endpoint pose as a soft cost;
      // all kinematic and full-body road/object constraints retain priority.
      const auto & target = *terminal_reference_pose_;
      const auto & reference = ref_points.at(i).pose;
      const double target_yaw = tf2::getYaw(target.orientation);
      const double delta = tf2::getYaw(reference.orientation) - target_yaw;
      triplet_T_vec.emplace_back(i * D_x, i * D_x, std::cos(delta));
      triplet_T_vec.emplace_back(i * D_x + 1, i * D_x + 1, 1.0);
      T_vec(i * D_x) =
        -std::sin(target_yaw) * (reference.position.x - target.position.x) +
        std::cos(target_yaw) * (reference.position.y - target.position.y);
      T_vec(i * D_x + 1) = std::atan2(std::sin(delta), std::cos(delta));
      continue;
    }
    const double alpha = ref_points.at(i).alpha;

    triplet_T_vec.push_back(Eigen::Triplet<double>(i * D_x, i * D_x, std::cos(alpha)));
    triplet_T_vec.push_back(Eigen::Triplet<double>(i * D_x, i * D_x + 1, offset * std::cos(alpha)));
    triplet_T_vec.push_back(Eigen::Triplet<double>(i * D_x + 1, i * D_x + 1, 1.0));

    T_vec(i * D_x) = -offset * std::sin(alpha);
  }
  Eigen::SparseMatrix<double> sparse_T_mat(N_x, N_x);
  sparse_T_mat.setFromTriplets(triplet_T_vec.begin(), triplet_T_vec.end());
  time_keeper_->end_track("objectiveMatrix_Tmatrix");

  // NOTE: min J(v) = min (v'Hv + v'g)
  time_keeper_->start_track("objectiveMatrix_Hx");
  Eigen::MatrixXd H_x = Eigen::MatrixXd::Zero(N_x, N_x);
  H_x.triangularView<Eigen::Upper>() =
    Eigen::MatrixXd(sparse_T_mat.transpose() * val_mat.Q * sparse_T_mat);
  H_x.triangularView<Eigen::Lower>() = H_x.transpose();
  time_keeper_->end_track("objectiveMatrix_Hx");

  time_keeper_->start_track("objectiveMatrix_Hg");
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(N_v, N_v);
  H.block(0, 0, N_x, N_x) = H_x;
  H.block(N_x, N_x, N_u, N_u) = val_mat.R;

  Eigen::VectorXd g = Eigen::VectorXd::Zero(N_v);
  g.segment(0, N_x) = T_vec.transpose() * val_mat.Q * sparse_T_mat;
  g.segment(N_x + N_u, N_s) = mpt_param_.soft_collision_free_weight * Eigen::VectorXd::Ones(N_s);
  if ((mpt_param_.straight_reference_weight > 0.0 || mpt_param_.curve_reference_weight > 0.0) &&
      centering_ref_points_.size() >= 2) {
    std::vector<double> clearance_reference(centering_ref_points_.size(), 0.0);
    if (mpt_param_.anticipate_body_clearance && mpt_param_.hard_footprint_constraint) {
      // Prepare the smallest required body offset before an approaching narrow
      // section reaches the current pose. Retain the selected lane centre when
      // it fits, and return to it after the restriction. This only changes the
      // soft reference; every physical bound and final footprint check remains.
      const double body_length = vehicle_info_.vehicle_length_m;
      const double half_width = vehicle_info_.vehicle_width_m / 2.0;
      for (size_t i = 0; i < centering_ref_points_.size(); ++i) {
        double distance = 0.0;
        double lower = -std::numeric_limits<double>::infinity();
        double upper = std::numeric_limits<double>::infinity();
        for (size_t j = i; j < centering_ref_points_.size(); ++j) {
          if (j > i) distance += autoware_utils::calc_distance2d(
            centering_ref_points_[j - 1].pose, centering_ref_points_[j].pose);
          if (distance > 3.0 * body_length) break;
          const auto & bounds = centering_ref_points_[j].footprint_bounds;
          const double tracking = std::max(0.0, mpt_param_.tracking_clearance_from_road);
          if (rosa::matches(vehicle_info_) && rosa::lowSide(
                centering_ref_points_[j].pose, 0., centering_ref_points_[j].getYaw())) {
            // Preview the low-section width, not the mirrors above the rail.
            const double edge = bounds.upper_bound + half_width - 1.96;
            const double other = bounds.lower_bound - half_width + 1.96;
            if (edge >= other && edge < 0.) {
              const double blend = std::clamp(3.0 - distance/body_length,0.,1.);
              upper=std::min(upper,blend*(edge-std::min(.025,(edge-other)/2.)));
            }
            continue;
          }
          const double lo = bounds.lower_bound + tracking +
            (-vehicle_info_.min_lateral_offset_m - half_width);
          const double hi = bounds.upper_bound - tracking -
            (vehicle_info_.max_lateral_offset_m - half_width);
          if (lo > hi || !std::isfinite(lo) || !std::isfinite(hi)) continue;
          // Complete the offset before the front reaches the restriction and
          // leave room to straighten the long rear body as it approaches.
          const double blend = std::clamp(3.0 - distance / body_length, 0.0, 1.0);
          if (lo > 0.0) lower = std::max(lower, blend * lo);
          if (hi < 0.0) upper = std::min(upper, blend * hi);
        }
        // Opposite upcoming requirements cannot share one preview offset.
        // Leave such a chicane to the original constrained optimization.
        if (lower <= upper) {
          const auto & current_bounds = centering_ref_points_[i].footprint_bounds;
          const double current_lower = current_bounds.lower_bound +
            (-vehicle_info_.min_lateral_offset_m - half_width);
          const double current_upper = current_bounds.upper_bound -
            (vehicle_info_.max_lateral_offset_m - half_width);
          const double current_offset = current_lower <= current_upper
            ? std::clamp(0.0, current_lower, current_upper) : 0.0;
          // Existing constraints already enforce the local offset. Only add
          // the preparation for a tighter section ahead, avoiding a permanent
          // extra bias from adding the same local clearance twice.
          clearance_reference[i] = std::clamp(0.0, lower, upper) - current_offset;
        }
      }
    }
    const size_t window = static_cast<size_t>(std::ceil(
      vehicle_info_.vehicle_length_m / mpt_param_.delta_arc_length));
    for (size_t i = 0; i + 1 < N_ref; ++i) {
      const auto & pose = ref_points[i].pose;
      double best_distance = std::numeric_limits<double>::max();
      double displacement = 0.0, alignment = 0.0, reference_ratio = 0.0;
      size_t nearest = 0;
      for (size_t j = 0; j + 1 < centering_ref_points_.size(); ++j) {
        const auto & a = centering_ref_points_[j].pose.position;
        const auto & b = centering_ref_points_[j + 1].pose.position;
        const double dx = b.x - a.x, dy = b.y - a.y, length = std::hypot(dx, dy);
        if (length < 1e-6) continue;
        const double px = pose.position.x - a.x, py = pose.position.y - a.y;
        const double t = std::clamp((px * dx + py * dy) / (length * length), 0.0, 1.0);
        const double distance = std::hypot(px - t * dx, py - t * dy);
        if (distance < best_distance) {
          best_distance = distance; nearest = j;
          reference_ratio = t;
          displacement = (dx * py - dy * px) / length;
          alignment = std::cos(ref_points[i].getYaw() - std::atan2(dy, dx));
        }
      }
      if (best_distance > 3.0 || alignment < 0.95) continue;
      double curvature = 0.0;
      for (size_t j = nearest > window ? nearest - window : 0;
           j < std::min(centering_ref_points_.size(), nearest + window + 2); ++j) {
        curvature = std::max(curvature, std::abs(centering_ref_points_[j].curvature));
      }
      // Keep the original lane reference through bends and all refinements.
      // This is a soft objective; road and obstacle constraints retain priority.
      const double weight = roadClearance(
        curvature, mpt_param_.straight_reference_weight, mpt_param_.curve_reference_weight);
      const double reference_offset = autoware::interpolation::lerp(
        clearance_reference[nearest], clearance_reference[nearest + 1], reference_ratio);
      // Increase the authority of the surveyed cross-section reference on approach.
      const bool prepare = rosa::matches(vehicle_info_) && reference_offset < 0.0 &&
        rosa::lowSide(pose, vehicle_info_.wheel_base_m, ref_points[i].getYaw());
      const double effective_weight = prepare ? 4.0 * weight : weight;
      H(i * D_x, i * D_x) += effective_weight * alignment * alignment;
      g(i * D_x) += effective_weight * alignment * (displacement - reference_offset);
    }
  }
  time_keeper_->end_track("objectiveMatrix_Hg");

  time_keeper_->comment(
    "N_ref=" + std::to_string(N_ref) + ", N_x=" + std::to_string(N_x) + ", N_u=" +
    std::to_string(N_u) + ", N_s=" + std::to_string(N_s) + ", N_v=" + std::to_string(N_v) +
    ", H=" + std::to_string(N_v) + "x" + std::to_string(N_v) + ", g=" + std::to_string(N_v));

  ObjectiveMatrix obj_matrix;
  if (mpt_param_.hard_footprint_constraint) {
    // A common positive objective scale leaves its minimizer and every
    // geometric constraint unchanged while conditioning the hard-bound QP.
    const double objective_scale = std::max(1.0, mpt_param_.soft_collision_free_weight);
    H /= objective_scale;
    g /= objective_scale;
  }
  obj_matrix.hessian = H;
  obj_matrix.gradient = g;

  return obj_matrix;
}

// Constraint: lb <= A u <= ub
// decision variable
// u := [initial state, steer angles, soft variables]
MPTOptimizer::ConstraintMatrix MPTOptimizer::calcConstraintMatrix(
  const StateEquationGenerator::Matrix & mpt_mat,
  const std::vector<ReferencePoint> & ref_points, const PlannerData & planner_data) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const size_t D_x = state_equation_generator_.getDimX();
  const size_t D_u = state_equation_generator_.getDimU();

  const size_t N_ref = ref_points.size();
  const size_t N_x = N_ref * D_x;
  const size_t N_u = (N_ref - 1) * D_u;

  // NOTE: The number of one-step slack variables.
  //       The number of all slack variables will be N_ref * N_slack.
  const size_t N_slack = getNumberOfSlackVariables();

  const size_t N_v = N_x + N_u + (mpt_param_.soft_constraint ? N_ref * N_slack : 0);

  const size_t N_collision_check = vehicle_circle_longitudinal_offsets_.size();

  // calculate indices of fixed points
  std::vector<size_t> fixed_points_indices;
  for (size_t i = 0; i < N_ref; ++i) {
    if (ref_points.at(i).fixed_kinematic_state) {
      fixed_points_indices.push_back(i);
    }
  }

  // calculate rows and cols of A
  // The extra footprint constraint applies from the current pose onward.
  // Historical points are not future vehicle poses; constraining them can
  // make a valid recovery depend on a road/object boundary already passed.
  const size_t hard_start = mpt_param_.hard_footprint_constraint && !mpt_param_.hard_constraint
    ? trajectory_utils::findEgoIndex(ref_points, continuity_pose_, ego_nearest_param_) : 0;
  const size_t hard_count = N_ref - hard_start;
  std::vector<double> tracking_blend(N_ref, 0.0);
  double forward_distance = tracking_ramp_progress_m_;
  for (size_t i = hard_start + 1; i < N_ref; ++i) {
    forward_distance += autoware_utils::calc_distance2d(ref_points[i - 1], ref_points[i]);
    tracking_blend[i] = std::clamp(forward_distance / vehicle_info_.vehicle_length_m, 0.0, 1.0);
  }
  size_t A_rows = 0;
  A_rows += N_x;
  if (mpt_param_.soft_constraint) {
    // Each circle contributes upper/lower bounds. Slack positivity is added
    // once per slack variable, not once per circle sharing an L-infinity slack.
    A_rows += 2 * N_ref * N_collision_check + N_ref * N_slack;
  }
  if (mpt_param_.hard_constraint) {
    A_rows += N_ref * N_collision_check;
  } else if (mpt_param_.hard_footprint_constraint) {
    A_rows += 2 * hard_count * physicalBodyOffsets(vehicle_info_).size();
  }
  A_rows += fixed_points_indices.size() * D_x;
  if (mpt_param_.steer_limit_constraint) {
    A_rows += N_u;
  }

  // NOTE: The following takes 1 [ms]
  time_keeper_->start_track("constraintMatrix_initialization");
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(A_rows, N_v);
  Eigen::VectorXd lb = Eigen::VectorXd::Constant(A_rows, -autoware::osqp_interface::INF);
  Eigen::VectorXd ub = Eigen::VectorXd::Constant(A_rows, autoware::osqp_interface::INF);
  time_keeper_->comment("Initialized A, lb, ub");
  time_keeper_->end_track("constraintMatrix_initialization");

  size_t A_rows_end = 0;

  // 1. State equation
  time_keeper_->start_track("constraintMatrix_stateEquation");
  A.block(0, 0, N_x, N_x) = Eigen::MatrixXd::Identity(N_x, N_x) - mpt_mat.A;
  A.block(0, N_x, N_x, N_u) = -mpt_mat.B;
  lb.segment(0, N_x) = mpt_mat.W;
  ub.segment(0, N_x) = mpt_mat.W;
  A_rows_end += N_x;
  time_keeper_->end_track("constraintMatrix_stateEquation");

  // 2. collision free
  // CX = C(Bv + w) + C \in R^{N_ref, N_ref * D_x}
  time_keeper_->start_track("constraintMatrix_collisionFree");
  for (size_t l_idx = 0; l_idx < N_collision_check; ++l_idx) {
    // create C := [cos(beta) | l cos(beta)]
    Eigen::SparseMatrix<double> C_sparse_mat(N_ref, N_x);
    std::vector<Eigen::Triplet<double>> C_triplet_vec;
    Eigen::VectorXd C_vec = Eigen::VectorXd::Zero(N_ref);

    // calculate C mat and vec
    for (size_t i = 0; i < N_ref; ++i) {
      const double beta = ref_points.at(i).beta.at(l_idx);
      const double lon_offset = vehicle_circle_longitudinal_offsets_.at(l_idx);

      C_triplet_vec.push_back(Eigen::Triplet<double>(i, i * D_x, 1.0 * std::cos(beta)));
      C_triplet_vec.push_back(Eigen::Triplet<double>(i, i * D_x + 1, lon_offset * std::cos(beta)));
      C_vec(i) = lon_offset * std::sin(beta);
    }
    C_sparse_mat.setFromTriplets(C_triplet_vec.begin(), C_triplet_vec.end());

    // calculate bounds
    const double bounds_offset =
      vehicle_info_.vehicle_width_m / 2.0 - vehicle_circle_radiuses_.at(l_idx);
    const auto & [part_ub, part_lb] = extractBounds(ref_points, l_idx, bounds_offset);

    // soft constraints
    if (mpt_param_.soft_constraint) {
      const size_t A_blk_rows = 2 * N_ref;

      // A := [C | O | ... | O | I | O | ...
      //      -C | O | ... | O | I | O | ...
      //          O    | O | ... | O | I | O | ... ]
      Eigen::MatrixXd A_blk = Eigen::MatrixXd::Zero(A_blk_rows, N_v);
      A_blk.block(0, 0, N_ref, N_x) = C_sparse_mat;
      A_blk.block(N_ref, 0, N_ref, N_x) = -C_sparse_mat;

      const size_t local_A_offset_cols = N_x + N_u + (!mpt_param_.l_inf_norm ? N_ref * l_idx : 0);
      A_blk.block(0, local_A_offset_cols, N_ref, N_ref) = Eigen::MatrixXd::Identity(N_ref, N_ref);
      A_blk.block(N_ref, local_A_offset_cols, N_ref, N_ref) =
        Eigen::MatrixXd::Identity(N_ref, N_ref);

      // lb := [lower_bound - C
      //        C - upper_bound
      //               O        ]
      Eigen::VectorXd lb_blk = Eigen::VectorXd::Zero(A_blk_rows);
      lb_blk.segment(0, N_ref) = -C_vec + part_lb;
      lb_blk.segment(N_ref, N_ref) = C_vec - part_ub;

      A.block(A_rows_end, 0, A_blk_rows, N_v) = A_blk;
      lb.segment(A_rows_end, A_blk_rows) = lb_blk;

      A_rows_end += A_blk_rows;
    }

    // Legacy hard constraints include the preferred additional clearance.
    if (mpt_param_.hard_constraint) {
      const size_t A_blk_rows = N_ref;
      Eigen::MatrixXd A_blk = Eigen::MatrixXd::Zero(A_blk_rows, N_v);
      A_blk.block(0, 0, N_ref, N_x) = C_sparse_mat;
      A.block(A_rows_end, 0, A_blk_rows, N_v) = A_blk;
      lb.segment(A_rows_end, A_blk_rows) = part_lb - C_vec;
      ub.segment(A_rows_end, A_blk_rows) = part_ub - C_vec;
      A_rows_end += A_blk_rows;
    }
  }
  if (mpt_param_.hard_footprint_constraint && !mpt_param_.hard_constraint) {
    // Constrain the actual asymmetric body sides, not the larger enclosing
    // circles used for the soft clearance preference. Samples along both sides
    // (at most one metre apart) guide the QP; the full polygon/edge check decides
    // whether the nonlinear, resampled result may be driven.
    std::optional<bool> anchor_inside;
    const auto body_offsets = physicalBodyOffsets(vehicle_info_);
    const double half_width = vehicle_info_.vehicle_width_m / 2.0;
    const double left = vehicle_info_.wheel_tread_m / 2.0 + vehicle_info_.left_overhang_m;
    const double right = -(vehicle_info_.wheel_tread_m / 2.0 + vehicle_info_.right_overhang_m);
    for (size_t body_index = 0; body_index < body_offsets.size(); ++body_index) {
      const double x = body_offsets[body_index];
      for (size_t i = hard_start; i < N_ref; ++i) {
        const double beta = ref_points.at(i).footprint_beta.at(body_index);
        const double cosine = std::cos(beta);
        const auto & bounds = ref_points.at(i).footprint_bounds_on_constraints.at(body_index);
        auto sides = rosa::matches(vehicle_info_) ? rosa::sides(x) : std::pair{left, right};
        const bool rail = rosa::matches(vehicle_info_) && rosa::lowSide(
          ref_points.at(i).pose, x, ref_points.at(i).getYaw());
        if (rail) sides.first = std::min(sides.first, 1.96);
        for (const double y : {sides.first, sides.second}) {
          // At the fixed rear axle, the yaw deviation is known exactly. A
          // zero-yaw tangent can falsely exclude an already feasible body
          // corner (recorded case: +6.5 mm linear vs -35.6 mm exact violation).
          // Linearize the rotation at that fixed yaw without changing bounds.
          const double yaw_anchor = ref_points.at(i).fixed_kinematic_state
            ? ref_points.at(i).fixed_kinematic_state->yaw : 0.0;
          const double rotated_cosine = std::cos(beta + yaw_anchor);
          const double rotated_sine = std::sin(beta + yaw_anchor);
          const double yaw_derivative = x * rotated_cosine - y * rotated_sine;
          A(A_rows_end, D_x * i) = cosine;
          A(A_rows_end, D_x * i + 1) = yaw_derivative;
          const double constant =
            x * rotated_sine + y * rotated_cosine - yaw_derivative * yaw_anchor;
          // A solved free state becomes the next cycle's fixed start. Leave
          // an interior reserve for solver residuals and interpolation so that
          // this transition cannot consume the mandatory physical clearance
          // (recorded synthetic failure: 1.07 mm beyond its hard interval).
          // The fixed state still satisfies the full original hard margin.
          // Reserve additional room for tracking error in future poses. The
          // current fixed pose must still satisfy the original hard margin;
          // it is never shifted or exempted from that physical constraint.
          // Build this additional reserve over one body length: lateral
          // position cannot jump at the next sample from a fixed start/yaw.
          // Carry progress through that transition across planning cycles.
          // Restarting the ramp at each new ego pose would shed the reserve
          // exactly when the vehicle reaches a previously protected point.
          // A reference reset starts a new transition. The original hard
          // margin and numerical reserve remain active throughout.
          // Allocate available slack on both sides of a surveyed bottleneck.
          // Keep both hard clearances and the solver residual reserve.
          const double slack = bounds.upper_bound - bounds.lower_bound + 2*half_width -
            (sides.first - sides.second);
          const double tracking = std::max(0.0, mpt_param_.tracking_clearance_from_road);
          const double numerical_reserve = ref_points.at(i).fixed_kinematic_state
            ? 0.0 : 0.01 + tracking_blend[i] *
              (rail ? std::clamp(0.5*slack-0.015 + (y>0 ? -.012 : .012),0.0,
                std::min(tracking,y>0 ? .015 : .05)) : tracking);
          if (y > 0.0) {
            ub(A_rows_end) = bounds.upper_bound + half_width - constant - numerical_reserve;
          } else {
            lb(A_rows_end) = bounds.lower_bound - half_width - constant + numerical_reserve;
          }
          // Keep a parallel lane available beside the bus even as queue
          // traffic departs. A lateral constraint on the body, independent
          // of the published road bounds and of individual actor IDs.
          if (rail && y < 0.0 && !ref_points.at(i).fixed_kinematic_state) {
            const auto & ref=ref_points.at(i);
            const double yaw=ref.getYaw();
            const auto & q=ref.pose.position;
            const auto * r=rosa::section(q.x+x*std::cos(yaw),q.y+x*std::sin(yaw),
                                        q.z,-2.45,-1.30);
            // A straight parallel-lane preference must end before the front
            // swings into a connector. Require continuous road ahead.
            const double preview=x+0.8*vehicle_info_.wheel_base_m;
            if (r && r->depth<0.5 &&
                rosa::section(q.x+preview*std::cos(yaw),q.y+preview*std::sin(yaw),
                              q.z,-2.45,-1.30)) {
              const double theta=yaw-r->yaw;
              const double lat=r->across(q.x,q.y);
              const double cosine_road=std::cos(theta);
              const double swept=x*std::sin(theta)+y*cosine_road;
              // The extra preference is limited to the remaining slack.
              // Keep the original road constraint on both sides.
              const double remaining=r->neighbour+r->depth-0.015-
                (sides.first-sides.second)-2*mpt_param_.hard_clearance_from_road;
              const double padding=mpt_param_.hard_clearance_from_road+
                std::clamp(remaining-0.035,0.,0.095);
              const double target=(-r->neighbour+padding-lat-swept)/cosine_road;
              if (remaining>0.035) lb(A_rows_end)=std::max(lb(A_rows_end),target);
            }
          }
          // At standstill the physical rear axle is fixed by separate equality
          // rows. A curved reference cross-section can misplace its rear corner.
          // Verify both complete padded poses before accepting this known value.
          if (i == hard_start && ref_points[i].fixed_kinematic_state &&
              std::abs(planner_data.ego_vel) < 0.05) {
            const auto & fixed = *ref_points[i].fixed_kinematic_state;
            const double value = cosine * fixed.lat + yaw_derivative * fixed.yaw;
            if (value < lb(A_rows_end) || value > ub(A_rows_end)) {
              if (!anchor_inside.has_value()) {
                const auto pose = ref_points[i].offsetDeviation(fixed.lat, fixed.yaw);
                const auto contains = [&](const auto & checked) {
                  return geometry_utils::containsStationaryFootprint(
                    checked, planner_data.left_bound, planner_data.right_bound,
                    vehicle_info_, mpt_param_.hard_clearance_from_road + 0.001);
                };
                anchor_inside = autoware_utils::calc_distance2d(pose, planner_data.ego_pose) < 0.02 &&
                  contains(pose) && contains(planner_data.ego_pose);
              }
              if (*anchor_inside) {
                lb(A_rows_end) = value;
                ub(A_rows_end) = value;
              }
            }
          }
          if (std::getenv("CARLA_MPT_FIXED_TRACE") && ref_points.at(i).fixed_kinematic_state) {
            const auto & fixed = *ref_points.at(i).fixed_kinematic_state;
            const double value = cosine * fixed.lat + yaw_derivative * fixed.yaw;
            if (value < lb(A_rows_end) || value > ub(A_rows_end)) {
              const auto fixed_pose = ref_points.at(i).offsetDeviation(fixed.lat, fixed.yaw);
              const auto body_pose = autoware_utils::calc_offset_pose(fixed_pose, x, y, 0.0);
              RCLCPP_WARN(logger_,
                "Fixed footprint evidence row=%zu ref=%zu body=%zu x=%.12f y=%.12f "
                "ref_xy=(%.12f,%.12f) ref_yaw=%.12f fixed_lat=%.12f fixed_yaw=%.12f "
                "beta=%.12f bounds=(%.12f,%.12f) fixed_xy=(%.12f,%.12f) "
                "body_xy=(%.12f,%.12f) value=%.12f interval=(%.12f,%.12f)",
                A_rows_end, i, body_index, x, y, ref_points.at(i).pose.position.x,
                ref_points.at(i).pose.position.y, ref_points.at(i).getYaw(), fixed.lat, fixed.yaw,
                beta, bounds.lower_bound, bounds.upper_bound, fixed_pose.position.x,
                fixed_pose.position.y, body_pose.position.x, body_pose.position.y,
                value, lb(A_rows_end), ub(A_rows_end));
            }
          }
          ++A_rows_end;
        }
      }
    }
  }
  if (mpt_param_.soft_constraint) {
    const size_t slack_count = N_ref * N_slack;
    A.block(A_rows_end, N_x + N_u, slack_count, slack_count) =
      Eigen::MatrixXd::Identity(slack_count, slack_count);
    lb.segment(A_rows_end, slack_count).setZero();
    A_rows_end += slack_count;
  }
  time_keeper_->end_track("constraintMatrix_collisionFree");

  // 3. fixed points constraint
  // X = B v + w where point is fixed
  time_keeper_->start_track("constraintMatrix_fixedPoints");
  time_keeper_->comment(
    "[calcConstraintMatrix] Fixed points count: " + std::to_string(fixed_points_indices.size()));
  for (const size_t i : fixed_points_indices) {
    A.block(A_rows_end, D_x * i, D_x, D_x) = Eigen::MatrixXd::Identity(D_x, D_x);

    lb.segment(A_rows_end, D_x) = ref_points.at(i).fixed_kinematic_state->toEigenVector();
    ub.segment(A_rows_end, D_x) = ref_points.at(i).fixed_kinematic_state->toEigenVector();

    A_rows_end += D_x;
  }
  time_keeper_->end_track("constraintMatrix_fixedPoints");

  // 4. steer angle limit
  time_keeper_->start_track("constraintMatrix_steerLimit");
  if (mpt_param_.steer_limit_constraint) {
    A.block(A_rows_end, N_x, N_u, N_u) = Eigen::MatrixXd::Identity(N_u, N_u);

    // The frame-aware state equation uses the physical steering input, not a
    // deviation from the reference steering angle.
    lb.segment(A_rows_end, N_u).setConstant(-mpt_param_.max_steer_rad);
    ub.segment(A_rows_end, N_u).setConstant(mpt_param_.max_steer_rad);

    // cppcheck-suppress unreadVariable
    A_rows_end += N_u;
  }
  time_keeper_->end_track("constraintMatrix_steerLimit");

  time_keeper_->comment(
    "N_ref=" + std::to_string(N_ref) + ", N_col=" + std::to_string(N_collision_check) +
    ", fixed=" + std::to_string(fixed_points_indices.size()) + ", A=" + std::to_string(A_rows) +
    "x" + std::to_string(N_v) + ", rows_end=" + std::to_string(A_rows_end));

  return ConstraintMatrix{A, lb, ub};
}

void MPTOptimizer::addSteerWeightR(
  std::vector<Eigen::Triplet<double>> & R_triplet_vec,
  const std::vector<ReferencePoint> & ref_points) const
{
  const size_t D_u = state_equation_generator_.getDimU();

  const size_t N_ref = ref_points.size();
  const size_t N_u = (N_ref - 1) * D_u;

  // add steering rate : weight for (u(i) - u(i-1))^2
  for (size_t i = 0; i < N_u - 1; ++i) {
    R_triplet_vec.push_back(Eigen::Triplet<double>(i, i, mpt_param_.steer_rate_weight));
    R_triplet_vec.push_back(Eigen::Triplet<double>(i + 1, i, -mpt_param_.steer_rate_weight));
    R_triplet_vec.push_back(Eigen::Triplet<double>(i, i + 1, -mpt_param_.steer_rate_weight));
    R_triplet_vec.push_back(Eigen::Triplet<double>(i + 1, i + 1, mpt_param_.steer_rate_weight));
  }
}

std::optional<Eigen::VectorXd> MPTOptimizer::calcOptimizedSteerAngles(
  const std::vector<ReferencePoint> & ref_points, const ObjectiveMatrix & obj_mat,
  const ConstraintMatrix & const_mat)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const size_t D_x = state_equation_generator_.getDimX();
  const size_t D_u = state_equation_generator_.getDimU();

  const size_t N_ref = ref_points.size();
  const size_t N_x = N_ref * D_x;
  const size_t N_u = (N_ref - 1) * D_u;
  const size_t N_slack = getNumberOfSlackVariables();
  const size_t N_v = N_x + N_u + N_ref * N_slack;

  // for manual warm start, calculate initial solution
  const auto u0 = [&]() -> std::optional<Eigen::VectorXd> {
    if (mpt_param_.enable_manual_warm_start) {
      if (prev_ref_points_ptr_ && 1 < prev_ref_points_ptr_->size()) {
        return calcInitialSolutionForManualWarmStart(ref_points, *prev_ref_points_ptr_);
      }
    }
    return std::nullopt;
  }();

  // for manual start, update objective and constraint matrix
  const auto [updated_obj_mat, updated_const_mat] =
    updateMatrixForManualWarmStart(obj_mat, const_mat, u0);

  // calculate matrices for qp
  const Eigen::MatrixXd & H = updated_obj_mat.hessian;
  const Eigen::MatrixXd & A = updated_const_mat.linear;
  const auto f = toStdVector(updated_obj_mat.gradient);
  const auto upper_bound = toStdVector(updated_const_mat.upper_bound);
  const auto lower_bound = toStdVector(updated_const_mat.lower_bound);

  // A corridor narrower than the complete vehicle has no valid hard interval.
  // Do not initialize OSQP with reversed bounds or reuse an earlier solution.
  for (size_t i = 0; i < lower_bound.size(); ++i) {
    if (!std::isfinite(lower_bound[i]) || !std::isfinite(upper_bound[i]) ||
        lower_bound[i] > upper_bound[i]) {
      RCLCPP_WARN(logger_, "No feasible interval for the full vehicle footprint");
      return std::nullopt;
    }
  }

  // A constraint containing only fixed state variables cannot be repaired by
  // more QP iterations. Prove that conflict directly instead of spending the
  // entire solver budget on it. Free/slack variables must remain free here.
  time_keeper_->start_track("checkFixedConstraints");
  std::vector<bool> known(N_v, false);
  Eigen::VectorXd fixed_values = Eigen::VectorXd::Zero(N_v);
  for (size_t i = 0; i < ref_points.size(); ++i) {
    if (!ref_points[i].fixed_kinematic_state) continue;
    const auto state = ref_points[i].fixed_kinematic_state->toEigenVector();
    for (size_t j = 0; j < D_x; ++j) {
      known[D_x * i + j] = true;
      fixed_values(D_x * i + j) = state(j) - (u0 ? (*u0)(D_x * i + j) : 0.0);
    }
  }
  for (Eigen::Index row = 0; row < A.rows(); ++row) {
    bool fixed_only = true;
    double value = 0.0;
    for (Eigen::Index col = 0; col < A.cols(); ++col) {
      if (A(row, col) == 0.0) continue;
      if (!known[col]) { fixed_only = false; break; }
      value += A(row, col) * fixed_values(col);
    }
    if (fixed_only && (value < lower_bound[row] - 1e-7 || value > upper_bound[row] + 1e-7)) {
      time_keeper_->end_track("checkFixedConstraints");
      RCLCPP_WARN(
        logger_, "Fixed state conflicts with current constraint row %ld: value=%.9f bounds=[%.9f, %.9f]",
        row, value, lower_bound[row], upper_bound[row]);
      return std::nullopt;
    }
  }
  time_keeper_->end_track("checkFixedConstraints");

#ifdef CARLA_BUS_USE_PIQP
  {
    autoware_utils::ScopedTimeTrack interior_track("solveFullInteriorQP", *time_keeper_);
    auto solved = solve_full_interior_qp(
      H, updated_obj_mat.gradient, A, updated_const_mat.lower_bound, updated_const_mat.upper_bound,
      mpt_param_.solver_max_iterations);
    if (!solved) {
    // Opt-in, one-shot evidence for isolated replay. Never change the QP or
    // accept an infeasible trajectory as a result of this diagnostic capture.
    static bool captured_failed_qp = false;
    const char * capture_prefix = std::getenv("CARLA_MPT_FAILED_QP_PREFIX");
    if (!capture_prefix && !rosa::survey().empty() &&
        ref_points.size()>8 && ref_points.size()<75)
      capture_prefix = "/tmp/rail-short";
    if (capture_prefix && !captured_failed_qp) {
      const std::string prefix(capture_prefix);
      std::ofstream matrix(prefix + "-matrix.csv");
      std::ofstream bounds(prefix + "-bounds.csv");
      std::ofstream references(prefix + "-references.csv");
      if (matrix && bounds && references) {
        matrix << std::setprecision(17) << "row,col,value\n";
        bounds << std::setprecision(17) << "row,lower,upper\n";
        references << std::setprecision(17) << "index,x,y,yaw,fixed,lat,yaw_error\n";
        for (Eigen::Index row = 0; row < A.rows(); ++row) {
          bounds << row << ',' << lower_bound[row] << ',' << upper_bound[row] << '\n';
          for (Eigen::Index col = 0; col < A.cols(); ++col) {
            if (A(row, col) != 0.0) matrix << row << ',' << col << ',' << A(row, col) << '\n';
          }
        }
        for (size_t i = 0; i < ref_points.size(); ++i) {
          const auto & ref = ref_points[i];
          references << i << ',' << ref.pose.position.x << ',' << ref.pose.position.y
                     << ',' << ref.getYaw() << ',' << bool(ref.fixed_kinematic_state)
                     << ',' << (ref.fixed_kinematic_state ? ref.fixed_kinematic_state->lat : 0.0)
                     << ',' << (ref.fixed_kinematic_state ? ref.fixed_kinematic_state->yaw : 0.0) << '\n';
        }
        captured_failed_qp = true;
        RCLCPP_WARN(logger_, "Captured failed QP: %s rows=%ld cols=%ld stage=%zu",
          capture_prefix, A.rows(), A.cols(), static_cast<size_t>(refinement_index_));
      }
    }
    }
    if (solved && u0) *solved += *u0;
    return solved;
  }
#endif

  // Opt-in offline experiment. Default production path retains every row.
  const bool exact_presolve = std::getenv("CARLA_MPT_EXACT_REDUNDANCY") != nullptr;
  Eigen::MatrixXd reduced_A;
  auto solver_lower = lower_bound;
  auto solver_upper = upper_bound;
  std::vector<int> original_rows;
  time_keeper_->start_track("exactRedundancy");
  if (exact_presolve) {
    original_rows = exact_redundancy::retainedRows(A, lower_bound, upper_bound);
    reduced_A.resize(original_rows.size(), A.cols());
    solver_lower.resize(original_rows.size());
    solver_upper.resize(original_rows.size());
    for (size_t i = 0; i < original_rows.size(); ++i) {
      reduced_A.row(i) = A.row(original_rows[i]);
      solver_lower[i] = lower_bound[original_rows[i]];
      solver_upper[i] = upper_bound[original_rows[i]];
    }
  }
  const Eigen::MatrixXd & solver_A = exact_presolve ? reduced_A : A;
  time_keeper_->end_track("exactRedundancy");

  // initialize or update solver according to warm start
  time_keeper_->start_track("initOsqp");

  auto P_csc =
    autoware::osqp_interface::calCSCMatrixTrapezoidal(H);
  auto A_csc = autoware::osqp_interface::calCSCMatrix(solver_A);
  auto & workspace = solver_workspaces_.at(refinement_index_);
  const bool same_rows = workspace.original_constraint_rows == original_rows;
  if (same_rows && mpt_param_.enable_warm_start && workspace.n == H.rows() && workspace.m == solver_A.rows()) {
    P_csc = retainSparseStructure(P_csc, workspace.p_csc);
    A_csc = retainSparseStructure(A_csc, workspace.a_csc);
  }
  if (
    same_rows && workspace.solution_status == 1 && mpt_param_.enable_warm_start && workspace.n == H.rows() &&
    workspace.m == solver_A.rows() &&
    workspace.p_csc.m_row_idxs == P_csc.m_row_idxs &&
    workspace.p_csc.m_col_idxs == P_csc.m_col_idxs &&
    workspace.a_csc.m_row_idxs == A_csc.m_row_idxs &&
    workspace.a_csc.m_col_idxs == A_csc.m_col_idxs) {
    RCLCPP_INFO_EXPRESSION(logger_, enable_debug_info_, "warm start");
    workspace.solver->updateCscP(P_csc);
    workspace.solver->updateQ(f);
    workspace.solver->updateCscA(A_csc);
    workspace.solver->updateBounds(solver_lower, solver_upper);
  } else {
    RCLCPP_INFO_EXPRESSION(logger_, enable_debug_info_, "no warm start");
    workspace.solver =
      std::make_unique<autoware::osqp_interface::OSQPInterface>(osqp_epsilon_);
    // Set the adaptive interval before problem initialization. A fixed interval
    // avoids choosing it from machine-dependent setup/solve timing.
    workspace.solver->updateRhoInterval(std::max(0, mpt_param_.solver_rho_interval));
    // This is the augmented-Lagrangian solver penalty, not a trajectory cost
    // or geometric clearance. Keep the objective, bounds and tolerances intact.
    const double initial_rho = std::isfinite(mpt_param_.solver_initial_rho) &&
      mpt_param_.solver_initial_rho > 0.0 ? mpt_param_.solver_initial_rho : 0.1;
    workspace.solver->updateRho(initial_rho);
    workspace.solver->initializeProblem(P_csc, A_csc, f, solver_lower, solver_upper);
  }
  workspace.solver->updateAlpha(mpt_param_.solver_relaxation_alpha);
  workspace.solver->updateMaxIter(std::max(1, mpt_param_.solver_max_iterations));
  workspace.n = H.rows();
  workspace.m = solver_A.rows();
  workspace.original_constraint_rows = original_rows;
  // OSQP matrix updates require an identical sparsity pattern, not only size.
  workspace.p_csc = P_csc;
  workspace.a_csc = A_csc;
  time_keeper_->end_track("initOsqp");

  // solve qp
  time_keeper_->start_track("solveOsqp");
  auto osqp_result = workspace.solver->optimize();
  // An iteration-limited numerical retry keeps exactly the same QP. Never retry an
  // infeasibility certificate or publish the original inaccurate solution.
  if (numerical_retry_available_ &&
      (osqp_result.solution_status == 2 || osqp_result.solution_status == -2)) {
    numerical_retry_available_ = false;
    auto retry = std::make_unique<autoware::osqp_interface::OSQPInterface>(osqp_epsilon_);
    retry->updateRhoInterval(25);
    retry->updateRho(1000.0);
    retry->initializeProblem(P_csc, A_csc, f, solver_lower, solver_upper);
    retry->updateAlpha(1.8);
    retry->updateMaxIter(std::min(7500, std::max(1, mpt_param_.solver_max_iterations)));
    auto retry_result = retry->optimize();
    if (retry_result.solution_status == 1) {
      osqp_result = std::move(retry_result);
      workspace.solver = std::move(retry);
    }
  }
  time_keeper_->comment(
    "stage=" + std::to_string(refinement_index_) +
    ", status=" + std::to_string(osqp_result.solution_status) +
    ", iterations=" + std::to_string(osqp_result.iteration_status));
  time_keeper_->end_track("solveOsqp");

  // Opt-in isolated-replay evidence for a slow, solved QP. Save the exact
  // matrices supplied to OSQP without changing costs, bounds or tolerances.
  // Nothing is written in the driving runtime unless this environment variable
  // is deliberately supplied. Iteration count avoids a machine-speed trigger.
  static bool captured_slow_qp = false;
  const char * slow_capture_prefix = std::getenv("CARLA_MPT_SLOW_QP_PREFIX");
  if (slow_capture_prefix && !captured_slow_qp &&
      osqp_result.iteration_status >= 5000) {
    const std::string prefix(slow_capture_prefix);
    std::ofstream hessian(prefix + "-hessian.csv");
    std::ofstream linear(prefix + "-linear.csv");
    std::ofstream gradient(prefix + "-gradient.csv");
    std::ofstream bounds(prefix + "-bounds.csv");
    std::ofstream metadata(prefix + "-metadata.csv");
    if (hessian && linear && gradient && bounds && metadata) {
      hessian << std::setprecision(17) << "row,col,value\n";
      linear << std::setprecision(17) << "row,col,value\n";
      gradient << std::setprecision(17) << "row,value\n";
      bounds << std::setprecision(17) << "row,lower,upper\n";
      metadata << "variables,constraints,status,iterations,refinement\n"
               << H.rows() << ',' << A.rows() << ',' << osqp_result.solution_status
               << ',' << osqp_result.iteration_status << ',' << refinement_index_ << '\n';
      for (Eigen::Index row = 0; row < H.rows(); ++row) {
        gradient << row << ',' << f[row] << '\n';
        for (Eigen::Index col = row; col < H.cols(); ++col) {
          if (H(row, col) != 0.0) hessian << row << ',' << col << ',' << H(row, col) << '\n';
        }
      }
      for (Eigen::Index row = 0; row < A.rows(); ++row) {
        bounds << row << ',' << lower_bound[row] << ',' << upper_bound[row] << '\n';
        for (Eigen::Index col = 0; col < A.cols(); ++col) {
          if (A(row, col) != 0.0) linear << row << ',' << col << ',' << A(row, col) << '\n';
        }
      }
      captured_slow_qp = hessian.good() && linear.good() && gradient.good() &&
                         bounds.good() && metadata.good();
    }
  }

  // check solution status
  const int solution_status = osqp_result.solution_status;
  workspace.solution_status = solution_status;
  RCLCPP_INFO_EXPRESSION(logger_, enable_debug_info_, "QP status=%d iterations=%d",
    solution_status, osqp_result.iteration_status);
  if (solution_status != 1) {
    workspace.solver->logUnsolvedStatus("[MPT]");
    // Opt-in, one-shot evidence for isolated replay. Never change the QP or
    // accept an infeasible trajectory as a result of this diagnostic capture.
    static bool captured_failed_qp = false;
    const char * capture_prefix = std::getenv("CARLA_MPT_FAILED_QP_PREFIX");
    if (capture_prefix && !captured_failed_qp) {
      const std::string prefix(capture_prefix);
      std::ofstream matrix(prefix + "-matrix.csv");
      std::ofstream bounds(prefix + "-bounds.csv");
      std::ofstream references(prefix + "-references.csv");
      if (matrix && bounds && references) {
        matrix << std::setprecision(17) << "row,col,value\n";
        bounds << std::setprecision(17) << "row,lower,upper\n";
        references << std::setprecision(17) << "index,x,y,yaw,fixed,lat,yaw_error\n";
        for (Eigen::Index row = 0; row < A.rows(); ++row) {
          bounds << row << ',' << lower_bound[row] << ',' << upper_bound[row] << '\n';
          for (Eigen::Index col = 0; col < A.cols(); ++col) {
            if (A(row, col) != 0.0) matrix << row << ',' << col << ',' << A(row, col) << '\n';
          }
        }
        for (size_t i = 0; i < ref_points.size(); ++i) {
          const auto & ref = ref_points[i];
          references << i << ',' << ref.pose.position.x << ',' << ref.pose.position.y
                     << ',' << ref.getYaw() << ',' << bool(ref.fixed_kinematic_state)
                     << ',' << (ref.fixed_kinematic_state ? ref.fixed_kinematic_state->lat : 0.0)
                     << ',' << (ref.fixed_kinematic_state ? ref.fixed_kinematic_state->yaw : 0.0) << '\n';
        }
        captured_failed_qp = true;
        RCLCPP_WARN(logger_, "Captured failed QP: %s rows=%ld cols=%ld stage=%zu",
          capture_prefix, A.rows(), A.cols(), static_cast<size_t>(refinement_index_));
      }
    }
    return std::nullopt;
  }

  // print iteration
  const int iteration_status = osqp_result.iteration_status;
  RCLCPP_INFO_EXPRESSION(logger_, enable_debug_info_, "iteration: %d", iteration_status);

  // get optimization result
  auto optimization_result =
    osqp_result.primal_solution;  // NOTE: const cannot be added due to the next operation.

  const auto has_invalid = std::any_of(
    optimization_result.begin(), optimization_result.end(),
    [](const auto v) { return !std::isfinite(v); });
  if (has_invalid || optimization_result.size() != N_v) {
    return std::nullopt;
  }
  const Eigen::VectorXd optimized_variables =
    Eigen::Map<Eigen::VectorXd>(&optimization_result[0], N_v);

  if (exact_presolve) {
    // Report residual against ALL original constraints, not just retained rows.
    const auto ax = (A * optimized_variables).eval();
    double residual = 0.;
    for (Eigen::Index i = 0; i < A.rows(); ++i)
      residual = std::max({residual, lower_bound[i]-ax[i], ax[i]-upper_bound[i]});
    RCLCPP_INFO(logger_, "Exact redundancy original_rows=%ld retained=%ld original_residual=%.12g",
                A.rows(), solver_A.rows(), residual);
  }

  if (u0) {  // manual warm start
    return static_cast<Eigen::VectorXd>(optimized_variables + *u0);
  }
  return optimized_variables;
}

Eigen::VectorXd MPTOptimizer::calcInitialSolutionForManualWarmStart(
  const std::vector<ReferencePoint> & ref_points,
  const std::vector<ReferencePoint> & prev_ref_points) const
{
  const size_t D_x = state_equation_generator_.getDimX();
  const size_t D_u = state_equation_generator_.getDimU();
  const size_t N_ref = ref_points.size();
  const size_t N_u = (N_ref - 1) * D_u;
  const size_t D_v = D_x + N_u;
  const size_t N_slack = getNumberOfSlackVariables();
  const size_t D_un = D_v + N_ref * N_slack;

  Eigen::VectorXd u0 = Eigen::VectorXd::Zero(D_un);

  const size_t nearest_idx = autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
    prev_ref_points, ref_points.front().pose, ego_nearest_param_.dist_threshold,
    ego_nearest_param_.yaw_threshold);

  // set previous lateral and yaw deviation
  u0(0) = prev_ref_points.at(nearest_idx).optimized_kinematic_state.lat;
  u0(1) = prev_ref_points.at(nearest_idx).optimized_kinematic_state.yaw;

  // set previous steer angles
  for (size_t i = 0; i < N_u; ++i) {
    const size_t prev_target_idx = std::min(nearest_idx + i, prev_ref_points.size() - 1);
    u0(D_x + i) = prev_ref_points.at(prev_target_idx).optimized_input;
  }

  // set previous slack variables
  for (size_t i = 0; i < N_ref; ++i) {
    const auto & slack_variables = ref_points.at(i).slack_variables;
    if (slack_variables) {
      for (size_t j = 0; j < slack_variables->size(); ++j) {
        u0(D_v + i * N_slack + j) = slack_variables->at(j);
      }
    }
  }

  return u0;
}

std::pair<MPTOptimizer::ObjectiveMatrix, MPTOptimizer::ConstraintMatrix>
MPTOptimizer::updateMatrixForManualWarmStart(
  const ObjectiveMatrix & obj_mat, const ConstraintMatrix & const_mat,
  const std::optional<Eigen::VectorXd> & u0) const
{
  if (!u0) {
    // not manual warm start
    return {obj_mat, const_mat};
  }

  const Eigen::MatrixXd & H = obj_mat.hessian;
  const Eigen::MatrixXd & A = const_mat.linear;

  auto updated_obj_mat = obj_mat;
  auto updated_const_mat = const_mat;

  Eigen::VectorXd & f = updated_obj_mat.gradient;
  Eigen::VectorXd & ub = updated_const_mat.upper_bound;
  Eigen::VectorXd & lb = updated_const_mat.lower_bound;

  // update gradient
  f += H * *u0;

  // update upper_bound and lower_bound
  const Eigen::VectorXd A_times_u0 = A * *u0;
  ub -= A_times_u0;
  lb -= A_times_u0;

  return {updated_obj_mat, updated_const_mat};
}

std::optional<std::vector<TrajectoryPoint>> MPTOptimizer::calcMPTPoints(
  std::vector<ReferencePoint> & ref_points, const Eigen::VectorXd & optimized_variables,
  [[maybe_unused]] const StateEquationGenerator::Matrix & mpt_mat) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const size_t D_x = state_equation_generator_.getDimX();
  const size_t D_u = state_equation_generator_.getDimU();

  const size_t N_ref = ref_points.size();
  const size_t N_x = N_ref * D_x;
  const size_t N_u = (N_ref - 1) * D_u;
  const size_t N_slack = getNumberOfSlackVariables();

  const Eigen::VectorXd states = optimized_variables.segment(0, N_x);
  const Eigen::VectorXd steer_angles = optimized_variables.segment(N_x, N_u);
  const Eigen::VectorXd slack_variables = optimized_variables.segment(N_x + N_u, N_ref * N_slack);

  // calculate trajectory points from optimization result
  std::vector<TrajectoryPoint> traj_points;
  for (size_t i = 0; i < N_ref; ++i) {
    auto & ref_point = ref_points.at(i);

    const double lat_error = states(i * D_x);
    const double yaw_error = states(i * D_x + 1);

    // validate optimization result
    if (mpt_param_.enable_optimization_validation) {
      if (
        mpt_param_.max_validation_lat_error < std::abs(lat_error) ||
        mpt_param_.max_validation_yaw_error < std::abs(yaw_error)) {
        return std::nullopt;
      }
    }

    // memorize optimization result (optimized_kinematic_state and optimized_input)
    ref_point.optimized_kinematic_state = KinematicState{lat_error, yaw_error};
    if (i == N_ref - 1) {
      ref_point.optimized_input = 0.0;
    } else {
      ref_point.optimized_input = steer_angles(i * D_u);
    }

    std::vector<double> tmp_slack_variables;
    for (size_t j = 0; j < N_slack; ++j) {
      tmp_slack_variables.push_back(slack_variables(i * N_slack + j));
    }
    ref_point.slack_variables = tmp_slack_variables;

    // update pose and velocity
    TrajectoryPoint traj_point;
    traj_point.pose = ref_point.offsetDeviation(lat_error, yaw_error);
    traj_point.longitudinal_velocity_mps = ref_point.longitudinal_velocity_mps;

    traj_points.push_back(traj_point);
  }

  return traj_points;
}

void MPTOptimizer::publishDebugTrajectories(
  const std_msgs::msg::Header & header, const std::vector<ReferencePoint> & ref_points,
  const std::vector<TrajectoryPoint> & mpt_traj_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // reference points
  const auto ref_traj = autoware::motion_utils::convertToTrajectory(
    trajectory_utils::convertToTrajectoryPoints(ref_points), header);
  debug_ref_traj_pub_->publish(ref_traj);

  // fixed reference points
  const auto fixed_traj_points = extractFixedPoints(ref_points);
  const auto fixed_traj = autoware::motion_utils::convertToTrajectory(fixed_traj_points, header);
  debug_fixed_traj_pub_->publish(fixed_traj);

  // mpt points
  const auto mpt_traj = autoware::motion_utils::convertToTrajectory(mpt_traj_points, header);
  debug_mpt_traj_pub_->publish(mpt_traj);
}

std::vector<TrajectoryPoint> MPTOptimizer::extractFixedPoints(
  const std::vector<ReferencePoint> & ref_points) const
{
  std::vector<TrajectoryPoint> fixed_traj_points;
  for (const auto & ref_point : ref_points) {
    if (ref_point.fixed_kinematic_state) {
      TrajectoryPoint fixed_traj_point;
      fixed_traj_point.pose = ref_point.offsetDeviation(
        ref_point.fixed_kinematic_state->lat, ref_point.fixed_kinematic_state->yaw);
      fixed_traj_points.push_back(fixed_traj_point);
    }
  }

  return fixed_traj_points;
}

double MPTOptimizer::getTrajectoryLength() const
{
  const double forward_traj_length = mpt_param_.num_points * mpt_param_.delta_arc_length;
  const double backward_traj_length = traj_param_.output_backward_traj_length;
  return forward_traj_length + backward_traj_length;
}

double MPTOptimizer::getDeltaArcLength() const
{
  return mpt_param_.delta_arc_length;
}

int MPTOptimizer::getNumberOfPoints() const
{
  return mpt_param_.num_points;
}

size_t MPTOptimizer::getNumberOfSlackVariables() const
{
  if (mpt_param_.soft_constraint) {
    if (mpt_param_.l_inf_norm) {
      return 1;
    }
    return vehicle_circle_longitudinal_offsets_.size();
  }
  return 0;
}

std::optional<double> MPTOptimizer::calcNormalizedAvoidanceCost(
  const ReferencePoint & ref_point) const
{
  const double negative_avoidance_cost = std::min(
    -ref_point.bounds.lower_bound - mpt_param_.avoidance_cost_margin,
    ref_point.bounds.upper_bound - mpt_param_.avoidance_cost_margin);
  if (0 <= negative_avoidance_cost) {
    return {};
  }
  return std::clamp(-negative_avoidance_cost / mpt_param_.max_avoidance_cost, 0.0, 1.0);
}
}  // namespace autoware::path_optimizer
