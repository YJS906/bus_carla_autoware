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

#include "footprint.hpp"
#include "height.hpp"

#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>
#include <tf2/utils.hpp>

#include <geometry_msgs/msg/pose.hpp>

#include <boost/geometry/algorithms/envelope.hpp>
#include <boost/geometry/algorithms/convert.hpp>
#include <boost/geometry/algorithms/convex_hull.hpp>
#include <boost/geometry/algorithms/correct.hpp>

#include <lanelet2_core/geometry/Polygon.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>
#include <vector>

namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
{
namespace
{
bool finite_pose(const geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  const auto n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
    std::isfinite(n) && n > 1e-12;
}

SweptObjectFootprint body_sweep(
  const geometry_msgs::msg::Pose & from, const geometry_msgs::msg::Pose & to,
  const double half_length, const double half_width)
{
  const autoware_utils::Polygon2d rectangle{
    {{-half_length, -half_width}, {half_length, -half_width},
     {half_length, half_width}, {-half_length, half_width}, {-half_length, -half_width}}, {}};
  const auto a = project_to_pose(rectangle, from);
  const auto b = project_to_pose(rectangle, to);
  const auto angle = autoware_utils::normalize_radian(
    tf2::getYaw(to.orientation) - tf2::getYaw(from.orientation));
  // The corner arc can extend beyond the endpoint chord. A square with this
  // half-size encloses that circular sag, including every intermediate body.
  const auto sag = std::hypot(half_length, half_width) * (1.0 - std::cos(angle / 2.0));
  autoware_utils::MultiPoint2d corners;
  for (const auto & polygon : {a, b}) {
    for (const auto & point : polygon.outer()) {
      for (const auto dx : {-sag, sag}) {
        for (const auto dy : {-sag, sag}) corners.emplace_back(point.x() + dx, point.y() + dy);
      }
    }
  }
  SweptObjectFootprint result;
  boost::geometry::convex_hull(corners, result.polygon);
  boost::geometry::correct(result.polygon);
  result.start_pose = from;
  result.end_pose = to;
  return result;
}
}  // namespace

ObjectFootprintPredictions make_forward_footprints(
  const std::vector<autoware_perception_msgs::msg::PredictedObject> & obstacles,
  const PlannerParam & params, const double hold_margin,
  const std::unordered_set<std::string> * active_objects)
{
  ObjectFootprintPredictions result;
  result.reserve(obstacles.size());
  for (const auto & object : obstacles) {
    const double hysteresis =
      !active_objects || active_objects->count(autoware_utils::to_hex_string(object.object_id))
        ? hold_margin : 0.0;
    std::vector<SweptObjectFootprint> sweeps;
    const auto & initial = object.kinematics.initial_pose_with_covariance.pose;
    bool fallback = object.kinematics.predicted_paths.empty();
    std::set<std::vector<double>> seen;
    for (const auto & path : object.kinematics.predicted_paths) {
      const auto dt = path.time_step.sec + path.time_step.nanosec * 1e-9;
      if (!(dt > 0.0) || !std::isfinite(dt) || path.path.empty() || !finite_pose(initial) ||
          !(params.time_horizon > 0.0) || !(object.shape.dimensions.x > 0.0) ||
          !(object.shape.dimensions.y > 0.0)) {
        fallback = true;
        continue;
      }
      if ((path.path.size() - 1) * dt + 1e-9 < params.time_horizon) fallback = true;
      std::vector<geometry_msgs::msg::Pose> poses{initial};
      for (size_t i = 0; i < path.path.size(); ++i) {
        if (!finite_pose(path.path[i])) {
          fallback = true;
          break;
        }
        if (i * dt <= params.time_horizon + 1e-9) {
          poses.push_back(path.path[i]);
          if (i * dt + 1e-9 >= params.time_horizon) break;
        } else {
          if (i > 0 && (i - 1) * dt < params.time_horizon) {
            const auto ratio = (params.time_horizon - (i - 1) * dt) / dt;
            auto pose = path.path[i - 1];
            const auto & next = path.path[i];
            pose.position.x += ratio * (next.position.x - pose.position.x);
            pose.position.y += ratio * (next.position.y - pose.position.y);
            pose.position.z += ratio * (next.position.z - pose.position.z);
            const auto angle = autoware_utils::normalize_radian(
              tf2::getYaw(next.orientation) - tf2::getYaw(pose.orientation));
            pose.orientation = autoware_utils::create_quaternion_from_yaw(
              tf2::getYaw(pose.orientation) + ratio * angle);
            poses.push_back(pose);
          }
          break;
        }
      }
      std::vector<double> key;
      for (const auto & pose : poses) {
        key.insert(key.end(), {pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)});
      }
      key.push_back(dt);
      // Duplicate hypotheses have identical geometry; every distinct branch is kept.
      if (!seen.insert(key).second) continue;
      const auto half_length = object.shape.dimensions.x / 2.0;
      const auto half_width = (object.shape.dimensions.y + params.extra_object_width) / 2.0 + hysteresis;
      for (size_t i = 1; i < poses.size(); ++i) {
        auto sweep = body_sweep(poses[i - 1], poses[i], half_length, half_width);
        if (i + 1 < poses.size()) sweep.clears_by_s = (i - 1) * dt;
        sweeps.push_back(std::move(sweep));
      }
    }
    if (fallback || sweeps.empty()) {
      sweeps.push_back({project_to_pose(make_forward_footprint(object, params, hysteresis), initial),
        initial, initial});
    }
    result.push_back(std::move(sweeps));
  }
  return result;
}

autoware_utils::Polygon2d make_forward_footprint(
  const autoware_perception_msgs::msg::PredictedObject & obstacle, const PlannerParam & params,
  const double hysteresis)
{
  const auto & shape = obstacle.shape.dimensions;
  const auto longitudinal_offset =
    shape.x / 2.0 +
    obstacle.kinematics.initial_twist_with_covariance.twist.linear.x * params.time_horizon;
  const auto lateral_offset = (shape.y + params.extra_object_width) / 2.0 + hysteresis;
  return autoware_utils::Polygon2d{
    {{longitudinal_offset, -lateral_offset},
     {longitudinal_offset, lateral_offset},
     {shape.x / 2.0, lateral_offset},
     {shape.x / 2.0, -lateral_offset},
     {longitudinal_offset, -lateral_offset}},
    {}};
}

autoware_utils::Polygon2d project_to_pose(
  const autoware_utils::Polygon2d & base_footprint, const geometry_msgs::msg::Pose & pose)
{
  const auto angle = tf2::getYaw(pose.orientation);
  const auto rotated_footprint = autoware_utils::rotate_polygon(base_footprint, angle);
  autoware_utils::Polygon2d footprint;
  for (const auto & p : rotated_footprint.outer())
    footprint.outer().emplace_back(p.x() + pose.position.x, p.y() + pose.position.y);
  return footprint;
}

void make_ego_footprint_rtree(EgoData & ego_data, const PlannerParam & params)
{
  ego_data.trajectory_footprints.clear();
  for (const auto & p : ego_data.trajectory)
    ego_data.trajectory_footprints.push_back(
      autoware_utils::to_footprint(
        p.pose, params.ego_longitudinal_offset, 0.0, params.ego_lateral_offset * 2.0));
  ego_data.trajectory_height_ranges.clear();
  ego_data.trajectory_height_ranges.reserve(ego_data.trajectory.size());
  for (const auto & point : ego_data.trajectory) {
    ego_data.trajectory_height_ranges.push_back(sphere_height_range(
      point.pose, params.ego_bounding_center, params.ego_bounding_radius, ego_data.height_padding));
  }
  // Velocity planning also receives poses from the already travelled approach.
  // Keep a past footprint only if it could touch the remaining bus corridor.
  // Each box contains the entire centre segment plus the body at ANY yaw,
  // including the rear swing and the existing stopping buffer. Include the
  // measured pose and retain history near a returning or overlapping route.
  const double radius = std::hypot(
    std::max(params.ego_longitudinal_offset, params.ego_rear_offset),
    params.ego_lateral_offset) + params.stop_distance_buffer;
  std::vector<BoxIndexPair> future_boxes;
  auto previous = ego_data.pose.position;
  bool valid = std::isfinite(radius) && radius > 0.0 &&
    std::isfinite(previous.x) && std::isfinite(previous.y) &&
    ego_data.first_trajectory_idx < ego_data.trajectory.size();
  for (size_t i = ego_data.first_trajectory_idx; valid && i < ego_data.trajectory.size(); ++i) {
    const auto & point = ego_data.trajectory[i].pose.position;
    valid = std::isfinite(point.x) && std::isfinite(point.y);
    if (valid) {
      future_boxes.emplace_back(autoware_utils::Box2d{
        {std::min(point.x, previous.x) - radius, std::min(point.y, previous.y) - radius},
        {std::max(point.x, previous.x) + radius, std::max(point.y, previous.y) + radius}}, i);
    }
    previous = point;
  }
  const Rtree remaining(future_boxes);
  // A past axle sample is not a proxy for the current rear during a turn.
  // For near segments enclose all intermediate attitudes about the axle.
  // Far segments use the same conservative boxes as the broad phase.
  auto & corridor = ego_data.remaining_body;
  corridor.clear();
  if (valid && ego_data.first_trajectory_idx > 0 && finite_pose(ego_data.pose) &&
      params.ego_rear_offset > 0 && params.ego_longitudinal_offset > 0 &&
      params.ego_lateral_offset > 0 && params.stop_distance_buffer >= 0) {
    auto last = ego_data.pose;
    const double buffer = params.stop_distance_buffer;
    for (const auto & [box, index] : future_boxes) {
      const auto & next = ego_data.trajectory[index].pose;
      if (!finite_pose(next)) {
        corridor.clear();
        break;
      }
      autoware_utils::Polygon2d swept;
      if (std::hypot(next.position.x - ego_data.pose.position.x,
                     next.position.y - ego_data.pose.position.y) > 3 * radius) {
        boost::geometry::convert(box, swept);
      } else {
        const double angle = autoware_utils::normalize_radian(
          tf2::getYaw(next.orientation) - tf2::getYaw(last.orientation));
        const double sag = radius * (1.0 - std::cos(angle / 2.0));
        autoware_utils::MultiPoint2d corners;
        for (const auto & pose : {last, next}) {
          const auto body = autoware_utils::to_footprint(
            pose, params.ego_longitudinal_offset, params.ego_rear_offset,
            2 * params.ego_lateral_offset);
          for (const auto & pt : body.outer()) {
            for (double dx : {-sag-buffer, sag+buffer}) {
              for (double dy : {-sag-buffer, sag+buffer})
                corners.emplace_back(pt.x()+dx, pt.y()+dy);
            }
          }
        }
        boost::geometry::convex_hull(corners, swept);
      }
      boost::geometry::correct(swept);
      corridor.push_back(std::move(swept));
      last = next;
    }
  }
  std::vector<BoxIndexPair> rtree_nodes;
  rtree_nodes.reserve(ego_data.trajectory_footprints.size());
  for (auto i = 0UL; i < ego_data.trajectory_footprints.size(); ++i) {
    const auto box =
      boost::geometry::return_envelope<autoware_utils::Box2d>(ego_data.trajectory_footprints[i]);
    if (valid && i < ego_data.first_trajectory_idx &&
        remaining.qbegin(boost::geometry::index::intersects(box)) == remaining.qend()) {
      continue;
    }
    rtree_nodes.emplace_back(box, i);
  }
  ego_data.rtree = Rtree(rtree_nodes);
}

}  // namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
