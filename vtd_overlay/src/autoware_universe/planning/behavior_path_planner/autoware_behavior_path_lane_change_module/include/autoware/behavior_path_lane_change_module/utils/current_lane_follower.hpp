// Copyright 2026 Selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__CURRENT_LANE_FOLLOWER_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__CURRENT_LANE_FOLLOWER_HPP_

#include <autoware/behavior_path_planner_common/utils/path_safety_checker/path_safety_checker_parameters.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <boost/geometry/algorithms/disjoint.hpp>
#include <boost/geometry/algorithms/is_empty.hpp>
#include <cmath>
#include <set>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner::utils::lane_change
{
// A separated source-lane follower is responsible for following ego's braking.
// It must not veto a merge solely because its constant-speed forecast catches
// ego in the lane ego is leaving. Target-lane rear vehicles remain RSS targets.
template<class CurrentPolygon, class TargetPolygon>
bool is_separated_current_lane_follower(
  const path_safety_checker::ExtendedPredictedObject & object,
  const geometry_msgs::msg::Pose & ego, const double rear_overhang,
  const CurrentPolygon & current, const TargetPolygon & target)
{
  using Classification = autoware_perception_msgs::msg::ObjectClassification;
  const auto label = object.classification.label;
  if (label != Classification::CAR && label != Classification::TRUCK &&
      label != Classification::BUS && label != Classification::TRAILER) return false;
  if (object.initial_polygon.outer().size() < 4 ||
      boost::geometry::is_empty(current) || boost::geometry::is_empty(target) ||
      boost::geometry::disjoint(object.initial_polygon, current) ||
      !boost::geometry::disjoint(object.initial_polygon, target)) return false;
  const auto yaw = tf2::getYaw(ego.orientation);
  if (std::cos(tf2::getYaw(object.initial_pose.orientation) - yaw) < std::cos(M_PI / 6)) {
    return false;
  }
  for (const auto & p : object.initial_polygon.outer()) {
    const auto longitudinal =
      (p.x() - ego.position.x) * std::cos(yaw) + (p.y() - ego.position.y) * std::sin(yaw);
    if (longitudinal >= -rear_overhang - 1.0) return false;
  }
  // A source-lane vehicle cutting into the target lane is not a simple follower.
  // Branches share prefixes and stopped vehicles repeat the same footprint at
  // every prediction time. The predicate below depends only on polygon geometry
  // and this fixed target lane, so evaluate each EXACT polygon once. Preserve
  // every distinct footprint, including later cut-ins and interior rings; the
  // original timed prediction messages and maneuver safety checks are untouched.
  using RingKey = std::vector<std::pair<double, double>>;
  using PolygonKey = std::vector<RingKey>;
  std::set<PolygonKey> inspected;
  for (const auto & prediction : object.predicted_paths) {
    for (const auto & point : prediction.path) {
      PolygonKey key;
      bool finite = true;
      const auto append_ring = [&](const auto & ring) {
        RingKey vertices;
        vertices.reserve(ring.size());
        for (const auto & vertex : ring) {
          finite = finite && std::isfinite(vertex.x()) && std::isfinite(vertex.y());
          vertices.emplace_back(vertex.x(), vertex.y());
        }
        key.push_back(std::move(vertices));
      };
      append_ring(point.poly.outer());
      for (const auto & ring : point.poly.inners()) append_ring(ring);
      // Non-finite geometry must follow the original predicate, never become a
      // cached clear result or an invalid ordered-container key.
      if (finite && !inspected.insert(std::move(key)).second) continue;
      if (!boost::geometry::disjoint(point.poly, target)) return false;
    }
  }
  return true;
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
#endif
