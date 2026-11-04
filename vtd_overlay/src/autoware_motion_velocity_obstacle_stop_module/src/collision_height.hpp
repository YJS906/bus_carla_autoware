// Copyright 2026
// Licensed under the Apache License, Version 2.0.
#ifndef OBSTACLE_STOP_HEIGHT_HPP_
#define OBSTACLE_STOP_HEIGHT_HPP_

#include "type_alias.hpp"
#include <autoware_utils_geometry/boost_geometry.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <array>
#include <optional>
#include <utility>

namespace autoware::motion_velocity_planner::obstacle_stop_height
{
using HeightRange = std::pair<double, double>;
std::optional<double> height_uncertainty(
  const std::array<double, 36> & covariance, double rotational_lever_arm);
std::optional<HeightRange> sphere_height_range(
  const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Point & center,
  double radius, double padding);
std::optional<HeightRange> object_height_range(
  const autoware_perception_msgs::msg::PredictedObject & object, double horizon);
std::optional<HeightRange> trajectory_height_range(
  const std::vector<TrajectoryPoint> & trajectory, const Odometry & odometry,
  const VehicleInfo & vehicle_info);
bool collision_height_possible(
  const std::vector<TrajectoryPoint> & trajectory, const Odometry & odometry,
  const VehicleInfo & vehicle_info,
  const autoware_perception_msgs::msg::PredictedObject & object,
  const geometry_msgs::msg::Pose & current_object_pose, double horizon);
bool height_ranges_overlap(
  const std::optional<HeightRange> & first, const std::optional<HeightRange> & second);
// One range per one-step XY polygon (current and previous trajectory pose).
// Invalid geometry is represented by nullopt and must retain the XY check.
std::vector<std::optional<HeightRange>> trajectory_step_height_ranges(
  const std::vector<TrajectoryPoint> & trajectory, const Odometry & odometry,
  const VehicleInfo & vehicle_info);
void filter_height_disjoint_steps(
  std::vector<autoware_utils_geometry::Polygon2d> & polygons,
  const std::vector<TrajectoryPoint> & trajectory, const Odometry & odometry,
  const VehicleInfo & vehicle_info,
  const autoware_perception_msgs::msg::PredictedObject & object,
  const geometry_msgs::msg::Pose & current_object_pose, double horizon);
}  // namespace autoware::motion_velocity_planner::obstacle_stop_height
#endif
