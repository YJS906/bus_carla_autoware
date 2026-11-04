// Copyright 2026 Selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__GOAL_STOPPING_CORRIDOR_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__GOAL_STOPPING_CORRIDOR_HPP_

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <cmath>
#include <optional>

namespace autoware::behavior_path_planner::utils::lane_change
{
// A service goal is not an obstacle. Keep the complete obstacle stop margin by checking
// a map-derived continuation, while requiring braking to finish before the actual goal.
// This copy is for collision checking only; the executable path still ends at the goal.
inline std::optional<autoware_internal_planning_msgs::msg::PathWithLaneId>
goal_stopping_corridor(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & continuation,
  const double shift_end_arc, const double stop_distance, const double checked_end)
{
  if (path.points.size() < 2 || continuation.points.size() < 2 ||
      !std::isfinite(shift_end_arc) || !std::isfinite(stop_distance) || stop_distance < 0.0 ||
      !std::isfinite(checked_end)) return std::nullopt;
  const auto length = motion_utils::calcArcLength(path.points);
  if (shift_end_arc + stop_distance > length + 1e-3) return std::nullopt;
  const auto & last = path.points.back().point.pose;
  const auto & first = continuation.points.front().point.pose;
  if (autoware_utils::calc_distance2d(last, first) > 0.01 ||
      std::abs(autoware_utils::normalize_radian(tf2::getYaw(last.orientation) -
        tf2::getYaw(first.orientation))) > 0.01) return std::nullopt;
  auto result = path;
  for (size_t i = 1; i < continuation.points.size(); ++i) {
    if (autoware_utils::calc_distance2d(result.points.back(), continuation.points[i]) < 1e-4)
      continue;
    result.points.push_back(continuation.points[i]);
  }
  if (motion_utils::calcArcLength(result.points) + 1e-3 < checked_end) return std::nullopt;
  return result;
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
#endif
