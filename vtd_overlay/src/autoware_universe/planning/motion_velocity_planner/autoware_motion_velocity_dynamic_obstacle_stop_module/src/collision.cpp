// Copyright 2023-2024 TIER IV, Inc.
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

#include "collision.hpp"

#include <boost/geometry/algorithms/distance.hpp>

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <boost/geometry.hpp>

#include <limits>
#include <optional>
#include <vector>

namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
{

std::optional<geometry_msgs::msg::Point> find_closest_collision_point(
  const EgoData & ego_data, const geometry_msgs::msg::Pose & object_pose,
  const autoware_utils::Polygon2d & object_footprint,
  const std::optional<HeightRange> & object_height)
{
  std::optional<geometry_msgs::msg::Point> closest_collision_point;
  auto closest_dist = std::numeric_limits<double>::max();
  std::vector<BoxIndexPair> rough_collisions;
  ego_data.rtree.query(
    boost::geometry::index::intersects(object_footprint), std::back_inserter(rough_collisions));
  for (const auto & rough_collision : rough_collisions) {
    const auto traj_idx = rough_collision.second;
    if (traj_idx < ego_data.trajectory_height_ranges.size() &&
        !height_ranges_overlap(ego_data.trajectory_height_ranges[traj_idx], object_height)) {
      continue;
    }
    const auto & ego_footprint = ego_data.trajectory_footprints[traj_idx];
    const auto & ego_pose = ego_data.trajectory[traj_idx].pose;
    const auto angle_diff = autoware_utils::normalize_radian(
      tf2::getYaw(ego_pose.orientation) - tf2::getYaw(object_pose.orientation));
    // Check objects at least 60 degrees from this trajectory sample's direction.
    if (std::abs(angle_diff) >= M_PI / 3.0) {
      autoware_utils::MultiPoint2d collision_points;
      boost::geometry::intersection(
        object_footprint.outer(), ego_footprint.outer(), collision_points);
      // Boundary intersections alone miss complete polygon containment.
      if (boost::geometry::intersects(object_footprint, ego_footprint)) {
        for (const auto & point : ego_footprint.outer()) {
          if (boost::geometry::covered_by(point, object_footprint)) collision_points.push_back(point);
        }
        for (const auto & point : object_footprint.outer()) {
          if (boost::geometry::covered_by(point, ego_footprint)) collision_points.push_back(point);
        }
      }
      for (const auto & coll_p : collision_points) {
        auto p = geometry_msgs::msg::Point().set__x(coll_p.x()).set__y(coll_p.y());
        const auto dist_to_ego = autoware::motion_utils::calcSignedArcLength(
          ego_data.trajectory, ego_data.pose.position, p);
        if (dist_to_ego < closest_dist) {
          closest_dist = dist_to_ego;
          closest_collision_point = p;
        }
      }
    }
  }
  return closest_collision_point;
}

std::vector<Collision> find_collisions(
  const EgoData & ego_data,
  const std::vector<autoware_perception_msgs::msg::PredictedObject> & objects,
  const ObjectFootprintPredictions & object_forward_footprints, const PlannerParam & params)
{
  std::vector<Collision> collisions;
  for (auto object_idx = 0UL; object_idx < objects.size(); ++object_idx) {
    const auto height = object_height_range(objects[object_idx], params.time_horizon);
    std::optional<geometry_msgs::msg::Point> collision;
    auto closest = std::numeric_limits<double>::infinity();
    for (const auto & sweep : object_forward_footprints[object_idx]) {
      // Both endpoint attitudes cover the segment's heading range; parallel
      // following traffic retains the existing crossing-angle policy.
      for (const auto & pose : {sweep.start_pose, sweep.end_pose}) {
        const auto point = find_closest_collision_point(ego_data, pose, sweep.polygon, height);
        if (!point) continue;
        const auto distance = autoware::motion_utils::calcSignedArcLength(
          ego_data.trajectory, ego_data.pose.position, *point);
        if (distance < closest) {
          closest = distance;
          collision = point;
        }
      }
    }
    if (collision) {
      Collision c;
      c.object_uuid = autoware_utils::to_hex_string(objects[object_idx].object_id);
      c.point = *collision;
      collisions.push_back(c);
    }
  }
  return collisions;
}

std::vector<Collision> find_rear_collisions(
  const EgoData & ego_data,
  const std::vector<autoware_perception_msgs::msg::PredictedObject> & objects,
  const ObjectFootprintPredictions & predictions, const PlannerParam & params)
{
  std::vector<Collision> result;
  if (!(params.ego_rear_offset > 0.0)) return result;
  const auto rear = autoware_utils::to_footprint(
    ego_data.pose, 0.0, params.ego_rear_offset, params.ego_lateral_offset * 2.0);
  const auto ego_height = sphere_height_range(
    ego_data.pose, params.ego_bounding_center, params.ego_bounding_radius, ego_data.height_padding);
  const auto buffer = std::max(0.0, params.stop_distance_buffer);
  // A longitudinal stop reserve extends the rear corridor along the road.
  // The sweep already includes the object width, lateral margin and hysteresis.
  const auto longitudinal_rear = autoware_utils::to_footprint(
    ego_data.pose, buffer, params.ego_rear_offset + buffer, params.ego_lateral_offset * 2.0);
  for (size_t i = 0; i < objects.size(); ++i) {
    if (!height_ranges_overlap(ego_height, object_height_range(objects[i], params.time_horizon))) {
      continue;
    }
    // The rear has no forward stopping target at which to apply the existing
    // stop buffer. Apply it to the rear conflict envelope itself to anticipate
    // a predicted intrusion before the physical rear footprint intersects it.
    // The original forward collision pipeline and every existing stop remain.
    bool conflict = false;
    for (const auto & sweep : predictions[i]) {
      for (const auto & pose : {sweep.start_pose, sweep.end_pose}) {
        const auto angle = autoware_utils::normalize_radian(
          tf2::getYaw(pose.orientation) - tf2::getYaw(ego_data.pose.orientation));
        if (std::abs(angle) < M_PI / 3.0 ||
            boost::geometry::distance(rear, sweep.polygon) > buffer) continue;

        // For opposite-direction travel project the advance onto the lateral
        // axis too. Retain the radial reserve for transverse approaches, and
        // account for lateral translation even if the reported yaw lags it.
        const auto dx = sweep.end_pose.position.x - sweep.start_pose.position.x;
        const auto dy = sweep.end_pose.position.y - sweep.start_pose.position.y;
        const auto length = std::hypot(dx, dy);
        const auto ego_yaw = tf2::getYaw(ego_data.pose.orientation);
        const auto lateral_fraction = length > 1e-6 ?
          std::abs(dy * std::cos(ego_yaw) - dx * std::sin(ego_yaw)) / length : 0.0;
        const auto lateral_reserve = buffer * std::min(
          1.0, std::max(lateral_fraction, std::abs(std::sin(angle))) / std::sin(M_PI / 3.0));
        if (std::abs(angle) <= 2.0 * M_PI / 3.0 ||
            boost::geometry::distance(longitudinal_rear, sweep.polygon) <= lateral_reserve) {
          conflict = true;
          break;
        }
      }
      if (conflict) break;
    }
    if (conflict) {
      Collision collision;
      collision.object_uuid = autoware_utils::to_hex_string(objects[i].object_id);
      collision.point = ego_data.pose.position;
      result.push_back(collision);
    }
  }
  return result;
}

}  // namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
