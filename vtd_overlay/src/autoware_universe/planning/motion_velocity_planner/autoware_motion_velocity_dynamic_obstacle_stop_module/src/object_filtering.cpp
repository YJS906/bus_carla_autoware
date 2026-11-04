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

#include "object_filtering.hpp"

#include "types.hpp"
#include "footprint.hpp"

#include <boost/geometry/algorithms/intersects.hpp>

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/geometry/pose_deviation.hpp>

#include <geometry_msgs/msg/detail/pose__struct.hpp>

#include <algorithm>
#include <vector>

namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
{

bool is_vehicle(const autoware_perception_msgs::msg::PredictedObject & object)
{
  constexpr auto is_vehicle_class = [](const auto & c) {
    // VTD reports vehicle actors as UNKNOWN. Include them without changing their classification
    // for other modules; all velocity, range, heading and collision checks still apply below.
    return c.label == autoware_perception_msgs::msg::ObjectClassification::UNKNOWN ||
           c.label == autoware_perception_msgs::msg::ObjectClassification::CAR ||
           c.label == autoware_perception_msgs::msg::ObjectClassification::BUS ||
           c.label == autoware_perception_msgs::msg::ObjectClassification::TRUCK ||
           c.label == autoware_perception_msgs::msg::ObjectClassification::TRAILER ||
           c.label == autoware_perception_msgs::msg::ObjectClassification::MOTORCYCLE ||
           c.label == autoware_perception_msgs::msg::ObjectClassification::BICYCLE;
  };
  return std::find_if(
           object.classification.begin(), object.classification.end(), is_vehicle_class) !=
         object.classification.end();
}

bool is_in_range(
  const autoware_perception_msgs::msg::PredictedObject & object,
  const TrajectoryPoints & ego_trajectory, const PlannerParam & params, const double hysteresis)
{
  const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  const auto offset = motion_utils::calcLateralOffset(ego_trajectory, pose.position);
  const auto range = params.minimum_object_distance_from_ego_trajectory +
                     params.ego_lateral_offset + object.shape.dimensions.y / 2.0 + hysteresis;
  if (std::abs(offset) <= range) return true;

  // Broad-phase filtering must include the forward footprint used by the
  // collision test. A crossing vehicle can still be outside the current
  // lateral range while its existing time-horizon footprint reaches our path.
  const auto travel = object.shape.dimensions.x / 2.0 +
    std::max(0.0, object.kinematics.initial_twist_with_covariance.twist.linear.x) *
    std::max(0.0, params.time_horizon);
  auto end = pose.position;
  const auto yaw = tf2::getYaw(pose.orientation);
  end.x += travel * std::cos(yaw);
  end.y += travel * std::sin(yaw);
  const auto end_offset = motion_utils::calcLateralOffset(ego_trajectory, end);
  if (std::abs(end_offset) <= range || offset * end_offset < 0.0) return true;
  // A supplied turning prediction can enter the corridor outside the old
  // constant-heading strip. Broad phase must include that geometry too.
  const auto prediction_range = params.minimum_object_distance_from_ego_trajectory +
    params.ego_lateral_offset + std::hypot(object.shape.dimensions.x / 2.0,
      (object.shape.dimensions.y + params.extra_object_width) / 2.0 + hysteresis);
  for (const auto & path : object.kinematics.predicted_paths) {
    const auto dt = path.time_step.sec + path.time_step.nanosec * 1e-9;
    if (!(dt > 0.0) || !std::isfinite(dt)) continue;
    auto previous = offset;
    for (size_t i = 0; i < path.path.size() && i * dt <= params.time_horizon + dt; ++i) {
      const auto & point = path.path[i].position;
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) continue;
      const auto lateral = motion_utils::calcLateralOffset(ego_trajectory, point);
      if (std::abs(lateral) <= prediction_range || previous * lateral < 0.0) return true;
      previous = lateral;
    }
  }
  return false;
};

bool is_not_too_close(
  const autoware_perception_msgs::msg::PredictedObject & object, const EgoData & ego_data,
  const double & ego_longitudinal_offset)
{
  const auto obj_arc_length = motion_utils::calcSignedArcLength(
    ego_data.trajectory, ego_data.pose.position,
    object.kinematics.initial_pose_with_covariance.pose.position);
  return std::abs(obj_arc_length) > ego_data.longitudinal_offset_to_first_trajectory_idx +
                                      ego_longitudinal_offset + object.shape.dimensions.x / 2.0;
};

bool is_laterally_separated_crossing(
  const autoware_perception_msgs::msg::PredictedObject & object, const EgoData & ego_data,
  const PlannerParam & params)
{
  const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  const auto angle = autoware_utils::normalize_radian(
    tf2::getYaw(pose.orientation) - tf2::getYaw(ego_data.pose.orientation));
  // A longitudinal-only proximity filter incorrectly discards a crossing
  // vehicle still well outside our side. Include it for the unchanged forward
  // footprint collision test; retain the original policy for parallel traffic.
  if (std::abs(std::cos(angle)) > 0.5) return false;
  const auto lateral = std::abs(
    autoware_utils::calc_lateral_deviation(ego_data.pose, pose.position));
  const auto object_lateral_extent =
    std::abs(std::sin(angle)) * object.shape.dimensions.x / 2.0 +
    std::abs(std::cos(angle)) * object.shape.dimensions.y / 2.0;
  return lateral > params.ego_lateral_offset + object_lateral_extent + params.hysteresis;
}

bool is_directly_approaching(
  const autoware_perception_msgs::msg::PredictedObject & object, const EgoData & ego_data,
  const PlannerParam & params)
{
  // Keep the earlier protection for a crossing footprint that already reaches
  // the current bus. Distant intersections around a curve do not qualify.
  if (is_laterally_separated_crossing(object, ego_data, params)) {
    const auto forward = project_to_pose(
      make_forward_footprint(object, params, params.hysteresis),
      object.kinematics.initial_pose_with_covariance.pose);
    const auto current_bus = autoware_utils::to_footprint(
      ego_data.pose, params.ego_longitudinal_offset, 0.0, params.ego_lateral_offset * 2.0);
    if (boost::geometry::intersects(forward, current_bus)) return true;
  }
  const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  const auto in_current_corridor = [&](const geometry_msgs::msg::Pose & reference) {
    const auto angle = autoware_utils::normalize_radian(
      tf2::getYaw(pose.orientation) - tf2::getYaw(reference.orientation));
    if (std::abs(angle) < M_PI_2 + M_PI_4) return false;
    const auto heading = tf2::getYaw(reference.orientation);
    const auto dx = pose.position.x - reference.position.x;
    const auto dy = pose.position.y - reference.position.y;
    if (dx * std::cos(heading) + dy * std::sin(heading) <= 0.0) return false;
    const auto lateral = std::abs(
      autoware_utils::calc_lateral_deviation(reference, pose.position));
    const auto object_lateral_extent =
      std::abs(std::sin(angle)) * object.shape.dimensions.x / 2.0 +
      std::abs(std::cos(angle)) * object.shape.dimensions.y / 2.0;
    return lateral <= params.ego_lateral_offset + object_lateral_extent +
      params.extra_object_width / 2.0 + params.hysteresis;
  };
  if (in_current_corridor(ego_data.pose)) return true;
  if (ego_data.trajectory.empty()) return false;
  // A bus returning to its lane can still be yawed relative to its local
  // planned path. Include that local direction, never a distant curve sample.
  auto local_reference = ego_data.pose;
  const auto index = autoware::motion_utils::findNearestIndex(
    ego_data.trajectory, ego_data.pose.position);
  local_reference.orientation = ego_data.trajectory[index].pose.orientation;
  return in_current_corridor(local_reference);
}

bool is_unavoidable(
  const autoware_perception_msgs::msg::PredictedObject & object,
  const geometry_msgs::msg::Pose & ego_pose,
  const std::optional<geometry_msgs::msg::Pose> & ego_earliest_stop_pose,
  const PlannerParam & params)
{
  constexpr auto same_direction_diff_threshold = M_PI_2 + M_PI_4;
  const auto & o_pose = object.kinematics.initial_pose_with_covariance.pose;
  const auto o_yaw = tf2::getYaw(o_pose.orientation);
  const auto ego_yaw = tf2::getYaw(ego_pose.orientation);
  const auto yaw_diff = std::abs(autoware_utils::normalize_radian(o_yaw - ego_yaw));
  const auto opposite_heading = yaw_diff > same_direction_diff_threshold;
  const auto collision_distance_threshold =
    params.ego_lateral_offset + object.shape.dimensions.y / 2.0 + params.hysteresis;
  const auto lat_distance =
    std::abs(autoware_utils::calc_lateral_deviation(o_pose, ego_pose.position));
  auto has_collision = opposite_heading && lat_distance <= collision_distance_threshold;
  if (ego_earliest_stop_pose) {
    const auto direction_yaw = std::atan2(
      o_pose.position.y - ego_earliest_stop_pose->position.y,
      o_pose.position.x - ego_earliest_stop_pose->position.x);
    const auto yaw_diff_at_earliest_stop_pose =
      std::abs(autoware_utils::normalize_radian(o_yaw - direction_yaw));
    const auto lat_distance_at_earliest_stop_pose =
      std::abs(autoware_utils::calc_lateral_deviation(o_pose, ego_earliest_stop_pose->position));
    const auto collision_at_earliest_stop_pose =
      yaw_diff_at_earliest_stop_pose > same_direction_diff_threshold &&
      lat_distance_at_earliest_stop_pose <= collision_distance_threshold;
    has_collision |= collision_at_earliest_stop_pose;
  }
  return has_collision;
};

std::vector<autoware_perception_msgs::msg::PredictedObject> filter_predicted_objects(
  const std::vector<std::shared_ptr<PlannerData::Object>> & objects, const EgoData & ego_data,
  const PlannerParam & params, const double hysteresis)
{
  std::vector<autoware_perception_msgs::msg::PredictedObject> filtered_objects;
  for (const auto & object : objects) {
    const auto & predicted_object = object->predicted_object;
    const auto is_not_too_slow =
      predicted_object.kinematics.initial_twist_with_covariance.twist.linear.x >=
      params.minimum_object_velocity;
    if (
      is_vehicle(predicted_object) && is_not_too_slow &&
      is_in_range(predicted_object, ego_data.trajectory, params, hysteresis) &&
      (is_not_too_close(predicted_object, ego_data, params.ego_longitudinal_offset) ||
       is_laterally_separated_crossing(predicted_object, ego_data, params)) &&
      (!params.ignore_unavoidable_collisions ||
       is_laterally_separated_crossing(predicted_object, ego_data, params) ||
       !is_unavoidable(predicted_object, ego_data.pose, ego_data.earliest_stop_pose, params)))
      filtered_objects.push_back(predicted_object);
  }
  return filtered_objects;
}
}  // namespace autoware::motion_velocity_planner::dynamic_obstacle_stop
