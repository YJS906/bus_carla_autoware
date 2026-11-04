// Copyright 2026
// Licensed under the Apache License, Version 2.0.
#include "height.hpp"

#include <algorithm>
#include <cmath>

namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
{
namespace
{
std::optional<std::array<double, 3>> rotation_z(const geometry_msgs::msg::Quaternion & q)
{
  const auto n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(n) || n < 1e-12) return std::nullopt;
  return std::array<double, 3>{
    2.0 * (q.x * q.z - q.w * q.y) / n,
    2.0 * (q.y * q.z + q.w * q.x) / n,
    1.0 - 2.0 * (q.x * q.x + q.y * q.y) / n};
}
}  // namespace

std::optional<double> height_uncertainty(
  const std::array<double, 36> & covariance, const double rotational_lever_arm)
{
  for (const auto index : {14, 21, 28, 35}) {
    if (!std::isfinite(covariance[index]) || covariance[index] < 0.0) return std::nullopt;
  }
  return 3.0 * std::sqrt(covariance[14]) + 3.0 * std::abs(rotational_lever_arm) *
    std::sqrt(covariance[21] + covariance[28] + covariance[35]);
}

std::optional<HeightRange> sphere_height_range(
  const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Point & center,
  const double radius, const double padding)
{
  const auto row = rotation_z(pose.orientation);
  if (!row || !std::isfinite(radius) || radius <= 0.0 ||
      !std::isfinite(padding) || padding < 0.0) return std::nullopt;
  const auto z = pose.position.z +
    (*row)[0] * center.x + (*row)[1] * center.y + (*row)[2] * center.z;
  if (!std::isfinite(z)) return std::nullopt;
  return HeightRange{z - radius - padding, z + radius + padding};
}

std::optional<HeightRange> object_height_range(
  const autoware_perception_msgs::msg::PredictedObject & object, const double horizon)
{
  const auto & size = object.shape.dimensions;
  if (!(size.x > 0.0 && size.y > 0.0 && size.z > 0.0) ||
      !std::isfinite(horizon) || horizon < 0.0) return std::nullopt;
  const auto radius = 0.5 * std::hypot(size.x, size.y, size.z);
  const auto & k = object.kinematics;
  const auto & velocity = k.initial_twist_with_covariance.twist.linear;
  const auto speed = std::hypot(velocity.x, velocity.y, velocity.z);
  const auto margin = height_uncertainty(k.initial_pose_with_covariance.covariance, speed * horizon);
  const auto variance = k.initial_twist_with_covariance.covariance[14];
  if (!margin || !std::isfinite(variance) || variance < 0.0) return std::nullopt;
  const auto padding = *margin + 3.0 * horizon * std::sqrt(variance);
  const auto & initial = k.initial_pose_with_covariance.pose;
  const auto row = rotation_z(initial.orientation);
  auto result = sphere_height_range(initial, geometry_msgs::msg::Point{}, radius, padding);
  if (!result || !row) return std::nullopt;
  const auto include = [&](const double z) {
    if (!std::isfinite(z)) return false;
    result->first = std::min(result->first, z - radius - padding);
    result->second = std::max(result->second, z + radius + padding);
    return true;
  };
  // Include vertical constant-velocity travel and every supplied prediction.
  // No confidence pruning: a possible ramp connection keeps the collision.
  if (!include(initial.position.z + horizon *
      ((*row)[0] * velocity.x + (*row)[1] * velocity.y + (*row)[2] * velocity.z))) {
    return std::nullopt;
  }
  for (const auto & path : k.predicted_paths) {
    for (const auto & pose : path.path) {
      if (!include(pose.position.z)) return std::nullopt;
    }
  }
  return result;
}

bool height_ranges_overlap(
  const std::optional<HeightRange> & first, const std::optional<HeightRange> & second)
{
  // Unknown geometry retains the original collision check. Touching counts.
  return !first || !second ||
    (first->first <= second->second && second->first <= first->second);
}
}  // namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
