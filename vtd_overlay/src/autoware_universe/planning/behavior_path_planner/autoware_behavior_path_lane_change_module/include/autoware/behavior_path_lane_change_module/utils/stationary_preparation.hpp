// Copyright 2026 Selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__STATIONARY_PREPARATION_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__STATIONARY_PREPARATION_HPP_
#include <autoware/motion_utils/trajectory/interpolation.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <algorithm>
#include <cmath>
#include <optional>

namespace autoware::behavior_path_planner::utils::lane_change
{
// Generate a straight preparation from the stopped vehicle's actual pose. This is
// candidate geometry, never a safety verdict: all ordinary collision, road boundary,
// intersection-exit, curvature, acceleration and jerk checks still apply to it.
inline std::optional<autoware_internal_planning_msgs::msg::PathWithLaneId>
stationary_preparation_reference(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  const geometry_msgs::msg::Pose & ego, const double horizon)
{
  if (path.points.size() < 2 || !std::isfinite(horizon) || horizon < 0.0) return std::nullopt;
  const auto arc = motion_utils::calcSignedArcLength(
    path.points, path.points.front().point.pose.position, ego.position);
  const auto length = motion_utils::calcArcLength(path.points);
  if (!std::isfinite(arc) || arc < 0.0 || arc + horizon > length) return std::nullopt;
  const auto origin = motion_utils::calcInterpolatedPose(path.points, arc);
  const auto heading = tf2::getYaw(origin.orientation);
  const auto rotation = autoware_utils::normalize_radian(tf2::getYaw(ego.orientation) - heading);
  const auto offset = autoware_utils::calc_distance2d(ego, origin);
  if (!std::isfinite(offset) || offset > 1.0 || !std::isfinite(rotation) ||
      std::abs(rotation) > 0.05) return std::nullopt;
  for (double s = std::max(0.0, arc - 1.0); s <= arc + horizon; s += 0.25) {
    const auto pose = motion_utils::calcInterpolatedPose(path.points, s);
    if (std::abs(autoware_utils::normalize_radian(tf2::getYaw(pose.orientation) - heading)) > 0.02)
      return std::nullopt;
  }
  auto result = path;
  for (auto & point : result.points) {
    auto & pose = point.point.pose;
    const auto x = pose.position.x - origin.position.x;
    const auto y = pose.position.y - origin.position.y;
    pose.position.x = ego.position.x + x * std::cos(rotation) - y * std::sin(rotation);
    pose.position.y = ego.position.y + x * std::sin(rotation) + y * std::cos(rotation);
    pose.orientation = autoware_utils::create_quaternion_from_yaw(
      tf2::getYaw(pose.orientation) + rotation);
  }
  return result;
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
#endif
