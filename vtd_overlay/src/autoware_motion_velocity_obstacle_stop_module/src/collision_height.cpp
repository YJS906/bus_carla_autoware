// Copyright 2026
// Licensed under the Apache License, Version 2.0.
#include "collision_height.hpp"

#include <algorithm>
#include <cmath>

namespace autoware::motion_velocity_planner::obstacle_stop_height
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
  if (object.shape.type != autoware_perception_msgs::msg::Shape::BOUNDING_BOX) return std::nullopt;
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

std::optional<HeightRange> trajectory_height_range(
  const std::vector<TrajectoryPoint> & trajectory, const Odometry & odometry,
  const VehicleInfo & info)
{
  const auto dx = info.max_longitudinal_offset_m - info.min_longitudinal_offset_m;
  const auto dy = info.max_lateral_offset_m - info.min_lateral_offset_m;
  const auto dz = info.max_height_offset_m - info.min_height_offset_m;
  if (trajectory.empty() || !(dx > 0.0 && dy > 0.0 && dz > 0.0)) return std::nullopt;
  geometry_msgs::msg::Point center;
  center.x = (info.min_longitudinal_offset_m + info.max_longitudinal_offset_m) / 2.0;
  center.y = (info.min_lateral_offset_m + info.max_lateral_offset_m) / 2.0;
  center.z = (info.min_height_offset_m + info.max_height_offset_m) / 2.0;
  const auto radius = 0.5 * std::hypot(dx, dy, dz);
  // Use the supplied body attitude, just as the XY body checks do. The full
  // enclosing sphere and vertical localization uncertainty keep a broad bound.
  const auto padding = height_uncertainty(odometry.pose.covariance, 0.0);
  if (!padding) return std::nullopt;
  auto result = sphere_height_range(odometry.pose.pose, center, radius, *padding);
  if (!result) return std::nullopt;
  for (const auto & point : trajectory) {
    const auto next = sphere_height_range(point.pose, center, radius, *padding);
    if (!next) return std::nullopt;
    result->first = std::min(result->first, next->first);
    result->second = std::max(result->second, next->second);
  }
  return result;
}

bool collision_height_possible(
  const std::vector<TrajectoryPoint> & trajectory, const Odometry & odometry,
  const VehicleInfo & vehicle_info,
  const autoware_perception_msgs::msg::PredictedObject & object,
  const geometry_msgs::msg::Pose & current_object_pose, const double horizon)
{
  auto range = object_height_range(object, horizon);
  if (!range) return true;
  // Time compensation may move the object beyond its original pose; retain
  // that height as well, without shortening the supplied prediction envelope.
  auto current = object;
  current.kinematics.initial_pose_with_covariance.pose = current_object_pose;
  const auto current_range = object_height_range(current, horizon);
  if (!current_range) return true;
  range->first = std::min(range->first, current_range->first);
  range->second = std::max(range->second, current_range->second);
  return height_ranges_overlap(trajectory_height_range(trajectory, odometry, vehicle_info), range);
}

std::vector<std::optional<HeightRange>> trajectory_step_height_ranges(
  const std::vector<TrajectoryPoint> & trajectory, const Odometry & odometry,
  const VehicleInfo & info)
{
  std::vector<std::optional<HeightRange>> result(trajectory.size());
  const double dx = info.max_longitudinal_offset_m - info.min_longitudinal_offset_m;
  const double dy = info.max_lateral_offset_m - info.min_lateral_offset_m;
  const double dz = info.max_height_offset_m - info.min_height_offset_m;
  if (!(dx > 0.0 && dy > 0.0 && dz > 0.0)) return result;
  geometry_msgs::msg::Point center;
  center.x = (info.min_longitudinal_offset_m + info.max_longitudinal_offset_m) / 2.0;
  center.y = (info.min_lateral_offset_m + info.max_lateral_offset_m) / 2.0;
  center.z = (info.min_height_offset_m + info.max_height_offset_m) / 2.0;
  const double radius = 0.5 * std::hypot(dx, dy, dz);
  const double lever = std::hypot(center.x, center.y, center.z);
  // Preserve the existing height checker's uncertainty contract: full measured
  // body attitude and 3-sigma vertical localization uncertainty. The angular
  // interpolation bound below is additional; covariance inputs are unchanged.
  const auto padding = height_uncertainty(odometry.pose.covariance, 0.0);
  if (!padding) return result;
  const auto actual = sphere_height_range(odometry.pose.pose, center, radius, *padding);
  if (!actual) return result;
  for (size_t i = 0; i < trajectory.size(); ++i) {
    const auto & previous = trajectory[i == 0 ? 0 : i - 1].pose;
    const auto & current = trajectory[i].pose;
    auto range = actual;  // Keep the exact current body, including its attitude.
    bool valid = true;
    for (const auto & pose : {previous, current}) {
      const auto physical = sphere_height_range(pose, center, radius, *padding);
      // The XY current-pose error envelope also contains yaw-only poses.
      // Yaw does not change center height; include their upright body explicitly.
      auto upright = pose;
      upright.orientation = geometry_msgs::msg::Quaternion{};
      upright.orientation.w = 1.0;
      const auto level = sphere_height_range(upright, center, radius, *padding);
      if (!physical || !level) { valid = false; break; }
      range->first = std::min({range->first, physical->first, level->first});
      range->second = std::max({range->second, physical->second, level->second});
    }
    if (!valid) continue;
    const auto & a = previous.orientation;
    const auto & b = current.orientation;
    const double an = std::sqrt(a.x*a.x + a.y*a.y + a.z*a.z + a.w*a.w);
    const double bn = std::sqrt(b.x*b.x + b.y*b.y + b.z*b.z + b.w*b.w);
    if (!std::isfinite(an) || !std::isfinite(bn) || an < 1e-6 || bn < 1e-6) continue;
    const double dot = std::abs((a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w) / (an*bn));
    const double angle = 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
    // Every interpolated attitude is at most half the rotation arc away
    // from one endpoint. Expand the enclosing sphere's center by that arc;
    // this bounds intermediate roll/pitch as well as the endpoint boxes.
    const double rotation_padding = 0.5 * angle * lever;
    range->first -= rotation_padding;
    range->second += rotation_padding;
    result[i] = range;
  }
  return result;
}

void filter_height_disjoint_steps(
  std::vector<autoware_utils_geometry::Polygon2d> & polygons,
  const std::vector<TrajectoryPoint> & trajectory, const Odometry & odometry,
  const VehicleInfo & info,
  const autoware_perception_msgs::msg::PredictedObject & object,
  const geometry_msgs::msg::Pose & current_object_pose, const double horizon)
{
  if (polygons.size() != trajectory.size()) return;
  auto range = object_height_range(object, horizon);
  auto compensated = object;
  compensated.kinematics.initial_pose_with_covariance.pose = current_object_pose;
  const auto current_range = object_height_range(compensated, horizon);
  if (!range || !current_range) return;
  range->first = std::min(range->first, current_range->first);
  range->second = std::max(range->second, current_range->second);
  const auto steps = trajectory_step_height_ranges(trajectory, odometry, info);
  for (size_t i = 0; i < polygons.size(); ++i) {
    // Keep indices and trajectory coordinates unchanged. Empty polygons have
    // no XY intersection. All same-height/uncertain steps retain every margin.
    if (!height_ranges_overlap(steps[i], range)) polygons[i].clear();
  }
}
}  // namespace autoware::motion_velocity_planner::obstacle_stop_height
