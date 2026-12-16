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
#include "footprint.hpp"

#include <boost/geometry/algorithms/distance.hpp>

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <boost/geometry.hpp>

#include <algorithm>
#include <limits>
#include <optional>
#include <vector>

namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
{

std::optional<geometry_msgs::msg::Point> find_closest_collision_point(
  const EgoData & ego_data, const geometry_msgs::msg::Pose & object_pose,
  const autoware_utils::Polygon2d & object_footprint,
  const std::optional<HeightRange> & object_height,
  const std::optional<double> & reachable_distance_m)
{
  std::optional<geometry_msgs::msg::Point> closest_collision_point;
  auto closest_dist = std::numeric_limits<double>::max();
  std::vector<BoxIndexPair> rough_collisions;
  ego_data.rtree.query(
    boost::geometry::index::intersects(object_footprint), std::back_inserter(rough_collisions));
  std::optional<bool> clear_of_remaining_body;
  for (const auto & rough_collision : rough_collisions) {
    const auto traj_idx = rough_collision.second;
    if (traj_idx < ego_data.first_trajectory_idx && !ego_data.remaining_body.empty()) {
      // Reject only a history-only overlap. Keep the full prediction branch,
      // measured rear, future tail swing, returning routes and stop reserve.
      if (!clear_of_remaining_body.has_value()) {
        clear_of_remaining_body = std::none_of(
          ego_data.remaining_body.begin(), ego_data.remaining_body.end(),
          [&](const auto & body) { return boost::geometry::intersects(body, object_footprint); });
      }
      if (*clear_of_remaining_body) continue;
    }
    if (traj_idx < ego_data.trajectory_height_ranges.size() &&
        !height_ranges_overlap(ego_data.trajectory_height_ranges[traj_idx], object_height)) {
      continue;
    }
    // Euclidean rear-axle displacement is a lower bound on distance travelled
    // to this particular bus footprint, even on a curved or returning route.
    const auto & target = ego_data.trajectory[traj_idx].pose.position;
    if (reachable_distance_m && std::hypot(
        target.x - ego_data.pose.position.x, target.y - ego_data.pose.position.y) >
        *reachable_distance_m) continue;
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
      std::optional<double> reachable;
      if (sweep.clears_by_s && ego_data.braking_reserve_m && ego_data.acceleration_bound > 0.0) {
        const double t = *sweep.clears_by_s + params.add_duration_buffer;
        // Keep the full braking reserve even if the prediction says the
        // crossing will clear. Predictions ending in the road remain active.
        reachable = *ego_data.braking_reserve_m + ego_data.speed * t +
          0.5 * ego_data.acceleration_bound * t * t;
      }
      // Both endpoint attitudes cover the segment's heading range; parallel
      // following traffic retains the existing crossing-angle policy.
      for (const auto & pose : {sweep.start_pose, sweep.end_pose}) {
        const auto point = find_closest_collision_point(ego_data, pose, sweep.polygon, height, reachable);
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

bool stopped_vehicle_clear_of_corridor(
  const EgoData & ego, const autoware_perception_msgs::msg::PredictedObject & object,
  const PlannerParam & params)
{
  const auto & k = object.kinematics;
  const auto & v = k.initial_twist_with_covariance.twist.linear;
  const auto & origin = k.initial_pose_with_covariance.pose;
  const auto & dim = object.shape.dimensions;
  if (!(ego.speed < 0.1 && std::hypot(v.x, v.y) < 0.1 && dim.x > 0.0 && dim.y > 0.0) ||
      k.predicted_paths.empty() || ego.first_trajectory_idx >= ego.trajectory.size()) return false;
  const auto valid_pose = [](const auto & p) {
    const auto & q = p.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    return std::isfinite(p.position.x) && std::isfinite(p.position.y) &&
      std::abs(norm - 1.0) < 1e-3;
  };
  if (!valid_pose(origin) || !valid_pose(ego.pose) || !std::isfinite(dim.x) ||
      !std::isfinite(dim.y) || object.shape.type != object.shape.BOUNDING_BOX) return false;
  const double radius = 0.5 * std::hypot(dim.x, dim.y);
  double drift = 0.0;
  for (const auto & branch : k.predicted_paths) {
    const double dt = branch.time_step.sec + branch.time_step.nanosec * 1e-9;
    if (!(dt > 0.0 && params.time_horizon > 0.0) || branch.path.size() < 2 ||
        (branch.path.size() - 1) * dt + 1e-9 < params.time_horizon) return false;
    for (size_t i = 0; i < branch.path.size(); ++i) {
      const auto & pose = branch.path[i];
      if (!valid_pose(pose)) return false;
      const double angle = autoware_utils::normalize_radian(
        tf2::getYaw(pose.orientation) - tf2::getYaw(origin.orientation));
      const double bound = std::hypot(pose.position.x - origin.position.x,
        pose.position.y - origin.position.y) + radius * std::abs(angle);
      if (!(bound <= 0.1)) return false;
      drift = std::max(drift, bound);
      if (i * dt >= params.time_horizon) break;
    }
  }
  const auto obstacle = autoware_utils::to_polygon2d(object);
  const double bus_radius = std::hypot(std::max(params.ego_longitudinal_offset,
    params.ego_rear_offset), params.ego_lateral_offset);
  const double reserve = params.stop_distance_buffer + params.hysteresis +
    params.extra_object_width / 2.0 + drift;
  auto previous = ego.pose;
  double length = 0.0;
  for (size_t i = ego.first_trajectory_idx; i < ego.trajectory.size(); ++i) {
    const auto & next = ego.trajectory[i].pose;
    if (!valid_pose(next)) return false;
    const double segment = std::hypot(next.position.x - previous.position.x,
                                      next.position.y - previous.position.y);
    if (!std::isfinite(segment)) return false;
    length += segment;
    if (std::hypot(previous.position.x - origin.position.x, previous.position.y - origin.position.y)
        <= bus_radius + radius + reserve + segment) {
      autoware_utils::MultiPoint2d corners;
      for (const auto & end : {previous, next}) {
        const auto footprint = autoware_utils::to_footprint(end, params.ego_longitudinal_offset,
          params.ego_rear_offset, 2.0 * params.ego_lateral_offset);
        for (const auto & point : footprint.outer()) corners.push_back(point);
      }
      autoware_utils::Polygon2d sweep;
      boost::geometry::convex_hull(corners, sweep);
      const double angle = autoware_utils::normalize_radian(
        tf2::getYaw(next.orientation) - tf2::getYaw(previous.orientation));
      const double sag = bus_radius * (1.0 - std::cos(angle / 2.0));
      if (!(boost::geometry::distance(obstacle, sweep) > reserve + sag)) return false;
    }
    previous = next;
  }
  return length >= params.ego_longitudinal_offset + params.ego_rear_offset + reserve;
}

bool follows_traversed_lane(
  const EgoData & ego, const autoware_perception_msgs::msg::PredictedObject & object,
  const PlannerParam & params, const std::vector<geometry_msgs::msg::Pose> & trail)
{
  using Label = autoware_perception_msgs::msg::ObjectClassification;
  if (object.classification.size() != 1 || object.classification.front().label != Label::CAR ||
      object.shape.type != autoware_perception_msgs::msg::Shape::BOUNDING_BOX ||
      !(object.shape.dimensions.x > 0 && object.shape.dimensions.y > 0) ||
      !(object.kinematics.initial_twist_with_covariance.twist.linear.x >= 0)) return false;
  const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  const auto & p = pose.position;
  const auto car = autoware_utils::to_polygon2d(object);
  const auto bus = autoware_utils::to_footprint(
    ego.pose, params.ego_longitudinal_offset, params.ego_rear_offset, 2 * params.ego_lateral_offset);
  if (car.outer().empty() || bus.outer().empty()) return false;
  for (auto it = trail.rbegin(); it != trail.rend(); ++it) {
    // Use the incoming road tangent. The turning bus may now be orthogonal
    // to a car following the very same lane. Do not infer this from spawn roles.
    if (!(std::hypot(p.x-it->position.x, p.y-it->position.y) < 1.0 &&
          std::abs(p.z-it->position.z) < 2.0)) continue;
    const double yaw = tf2::getYaw(it->orientation);
    if (!(std::cos(yaw - tf2::getYaw(pose.orientation)) > 0.9659)) return false;
    const auto along = [&](const auto & pt) {
      return (pt.x()-p.x)*std::cos(yaw) + (pt.y()-p.y)*std::sin(yaw);
    };
    double nose = -std::numeric_limits<double>::infinity();
    for (const auto & pt : car.outer()) nose = std::max(nose, along(pt));
    return std::all_of(bus.outer().begin(), bus.outer().end(), [&](const auto & pt) {
      return along(pt) > nose + params.stop_distance_buffer;
    });
  }
  return false;
}

double rear_body_gap(
  const EgoData & ego, const autoware_perception_msgs::msg::PredictedObject & object,
  const PlannerParam & params)
{
  const auto rear = autoware_utils::to_footprint(
    ego.pose, 0.0, params.ego_rear_offset, params.ego_lateral_offset * 2.0);
  return boost::geometry::distance(rear, autoware_utils::to_polygon2d(object));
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
    if (conflict && rear_body_gap(ego_data, objects[i], params) > rear_reserve_range_m) {
      // Outside the 3 m body-to-body reserve, require a projected physical
      // intersection. A padded near miss alone must not stop a turning bus.
      auto physical_params = params;
      physical_params.extra_object_width = 0.0;
      const auto physical = make_forward_footprints({objects[i]}, physical_params, 0.0);
      conflict = std::any_of(physical.front().begin(), physical.front().end(), [&](const auto & path) {
        return boost::geometry::intersects(rear, path.polygon);
      });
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
