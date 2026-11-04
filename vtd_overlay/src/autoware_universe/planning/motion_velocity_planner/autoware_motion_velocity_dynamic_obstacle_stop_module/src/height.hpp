// Copyright 2026
// Licensed under the Apache License, Version 2.0.
#ifndef HEIGHT_HPP_
#define HEIGHT_HPP_

#include "types.hpp"

#include <array>
#include <optional>
#include <utility>

namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
{
using HeightRange = std::pair<double, double>;
std::optional<double> height_uncertainty(
  const std::array<double, 36> & covariance, double rotational_lever_arm);
std::optional<HeightRange> sphere_height_range(
  const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Point & center,
  double radius, double padding);
std::optional<HeightRange> object_height_range(
  const autoware_perception_msgs::msg::PredictedObject & object, double horizon);
bool height_ranges_overlap(
  const std::optional<HeightRange> & first, const std::optional<HeightRange> & second);
}  // namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
#endif
