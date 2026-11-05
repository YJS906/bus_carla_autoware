// Copyright 2024 Tier IV, Inc.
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

#include "autoware/behavior_velocity_intersection_module/object_manager.hpp"

#include "autoware/behavior_velocity_intersection_module/util.hpp"

#include <autoware/lanelet2_utils/geometry.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>  // for toPolygon2d

#include <boost/geometry/algorithms/convex_hull.hpp>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/intersection.hpp>

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/LineString.h>

#include <memory>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace autoware::behavior_velocity_planner
{
namespace bg = boost::geometry;

ObjectInfo::ObjectInfo(const unique_identifier_msgs::msg::UUID & uuid)
: uuid_str(util::to_string(uuid))
{
}

void ObjectInfo::initialize(
  const autoware_perception_msgs::msg::PredictedObject & object,
  std::optional<lanelet::ConstLanelet> attention_lanelet_opt,
  std::optional<lanelet::ConstLineString3d> stopline_opt,
  std::vector<lanelet::Id> signal_ids)
{
  predicted_object_ = object;
  attention_lanelet_opt_ = attention_lanelet_opt;
  stopline_opt_ = stopline_opt;
  signal_ids_ = std::move(signal_ids);
  dist_to_stopline_opt_ = std::nullopt;
  unsafe_interval_ = std::nullopt;
  safe_interval_ = std::nullopt;
  safe_under_traffic_control_ = false;
  calc_dist_to_stopline();
}

bool ObjectInfo::can_stop_at_red_signal(
  const double brake_deceleration, const double reaction_time, const double object_age,
  const double conflict_margin, lanelet::ConstLanelet ego_lane) const
{
  if (!stopline_opt_ || !attention_lanelet_opt_ || !dist_to_stopline_opt_) return false;
  const auto & object = predicted_object_;
  const auto & velocity = object.kinematics.initial_twist_with_covariance.twist.linear;
  const double speed = std::hypot(velocity.x, velocity.y);
  if (!std::isfinite(speed) || velocity.x < -0.05 || std::abs(velocity.y) > 0.5 ||
      !std::isfinite(object_age) || object_age < 0.0 || object_age > 0.5 ||
      !std::isfinite(brake_deceleration) || brake_deceleration <= 0.0 ||
      !std::isfinite(reaction_time) || reaction_time < 0.0 ||
      !std::isfinite(conflict_margin) || conflict_margin < 0.0 ||
      object.shape.type != autoware_perception_msgs::msg::Shape::BOUNDING_BOX ||
      !std::isfinite(object.shape.dimensions.x) || object.shape.dimensions.x <= 0.0 ||
      !std::isfinite(object.shape.dimensions.y) || object.shape.dimensions.y <= 0.0) return false;
  const auto lane = attention_lanelet_opt_.value();
  const auto body = autoware_utils::to_polygon2d(object.kinematics.initial_pose_with_covariance.pose, object.shape);
  const auto ego_polygon = ego_lane.polygon2d().basicPolygon();
  if (bg::intersects(body, ego_polygon)) return false;
  const auto pose = object.kinematics.initial_pose_with_covariance.pose;
  const double center_arc = autoware::experimental::lanelet2_utils::get_arc_coordinates(
    {lane}, pose).length;
  const auto before = lanelet::geometry::fromArcCoordinates(
    lane.centerline2d(), lanelet::ArcCoordinates{center_arc - 0.5, 0.0});
  const auto after = lanelet::geometry::fromArcCoordinates(
    lane.centerline2d(), lanelet::ArcCoordinates{center_arc + 0.5, 0.0});
  const auto & q = pose.orientation;
  const double heading = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  const double lane_heading = std::atan2(after.y() - before.y(), after.x() - before.x());
  if (!std::isfinite(heading) || std::cos(heading - lane_heading) < 0.9) return false;
  const double stop_arc = center_arc + dist_to_stopline_opt_.value();
  double front_arc = -std::numeric_limits<double>::infinity();
  for (const auto & corner : body.outer()) {
    auto corner_pose = pose;
    corner_pose.position.x = corner.x();
    corner_pose.position.y = corner.y();
    front_arc = std::max(front_arc,
      autoware::experimental::lanelet2_utils::get_arc_coordinates({lane}, corner_pose).length);
  }
  const double stopping_distance = speed * (reaction_time + object_age) +
    speed * speed / (2.0 * brake_deceleration);
  // Keep the whole front at least half a metre before the physical stopline.
  if (stop_arc - front_arc <= stopping_distance + 0.5) return false;
  // Also test the physical line: on a loop, a front corner can project onto
  // the earlier copy of a coordinate and appear behind the rear corner.
  const auto & stop_begin = stopline_opt_->front();
  const auto & stop_end = stopline_opt_->back();
  const double sx = stop_end.x() - stop_begin.x(), sy = stop_end.y() - stop_begin.y();
  const double crossing = sx * std::sin(lane_heading) - sy * std::cos(lane_heading);
  if (std::abs(crossing) < 0.1 * std::hypot(sx, sy) || std::abs(crossing) < 1e-6) {
    return false;
  }
  for (const auto & corner : body.outer()) {
    const double to_line =
      (sx * (stop_begin.y() - corner.y()) - sy * (stop_begin.x() - corner.x())) / crossing;
    if (!std::isfinite(to_line) || to_line <= stopping_distance + 0.5) return false;
  }
  // Merged attention lanes may loop back through this junction. Projecting a
  // conflict point onto the whole line picks an earlier, identical coordinate
  // behind the object. Preserve segment order and inspect its next conflict.
  const auto centerline = lane.centerline2d().basicLineString();
  double first_conflict_arc = std::numeric_limits<double>::infinity();
  double accumulated = 0.0;
  for (size_t i = 1; i < centerline.size(); ++i) {
    const auto & a = centerline[i - 1];
    const auto & b = centerline[i];
    const double dx = b.x() - a.x(), dy = b.y() - a.y();
    const double length = std::hypot(dx, dy);
    if (length < 1e-6) continue;
    const double begin = accumulated;
    accumulated += length;
    if (accumulated < front_arc) continue;
    std::vector<autoware_utils::LineString2d> conflicts;
    bg::intersection(autoware_utils::LineString2d{
      autoware_utils::Point2d{a.x(), a.y()}, autoware_utils::Point2d{b.x(), b.y()}},
      ego_polygon, conflicts);
    for (const auto & segment : conflicts) {
      double entry = std::numeric_limits<double>::infinity();
      double exit = -std::numeric_limits<double>::infinity();
      for (const auto & point : segment) {
        const double arc = begin + std::clamp(
          ((point.x() - a.x()) * dx + (point.y() - a.y()) * dy) / length, 0.0, length);
        entry = std::min(entry, arc);
        exit = std::max(exit, arc);
      }
      if (exit >= front_arc) first_conflict_arc = std::min(first_conflict_arc, entry);
    }
    if (std::isfinite(first_conflict_arc)) break;
  }
  // A stopline beyond the conflict, or a vehicle already inside it, is never exempt.
  return std::isfinite(front_arc) && std::isfinite(first_conflict_arc) &&
    first_conflict_arc > stop_arc + conflict_margin;
}

void ObjectInfo::update_safety(
  const std::optional<CollisionInterval> & unsafe_interval,
  const std::optional<CollisionInterval> & safe_interval, const bool safe_under_traffic_control)
{
  unsafe_interval_ = unsafe_interval;
  safe_interval_ = safe_interval;
  safe_under_traffic_control_ = safe_under_traffic_control;
}

std::optional<geometry_msgs::msg::Point> ObjectInfo::estimated_past_position(
  const double past_duration) const
{
  if (!attention_lanelet_opt_) {
    return std::nullopt;
  }
  const auto attention_lanelet = attention_lanelet_opt_.value();
  const auto current_arc_coords = autoware::experimental::lanelet2_utils::get_arc_coordinates(
    {attention_lanelet}, predicted_object_.kinematics.initial_pose_with_covariance.pose);
  const auto distance = current_arc_coords.distance;
  const auto past_length =
    current_arc_coords.length -
    predicted_object_.kinematics.initial_twist_with_covariance.twist.linear.x * past_duration;
  const auto past_point = lanelet::geometry::fromArcCoordinates(
    attention_lanelet.centerline2d(), lanelet::ArcCoordinates{past_length, distance});
  geometry_msgs::msg::Point past_position;
  past_position.x = past_point.x();
  past_position.y = past_point.y();
  return std::make_optional(past_position);
}

void ObjectInfo::calc_dist_to_stopline()
{
  if (!stopline_opt_ || !attention_lanelet_opt_) {
    return;
  }
  const auto attention_lanelet = attention_lanelet_opt_.value();
  const auto object_arc_coords = autoware::experimental::lanelet2_utils::get_arc_coordinates(
    {attention_lanelet}, predicted_object_.kinematics.initial_pose_with_covariance.pose);
  const auto stopline = stopline_opt_.value();
  geometry_msgs::msg::Pose stopline_center;
  stopline_center.position.x = (stopline.front().x() + stopline.back().x()) / 2.0;
  stopline_center.position.y = (stopline.front().y() + stopline.back().y()) / 2.0;
  stopline_center.position.z = (stopline.front().z() + stopline.back().z()) / 2.0;
  const auto stopline_arc_coords = autoware::experimental::lanelet2_utils::get_arc_coordinates(
    {attention_lanelet}, stopline_center);
  dist_to_stopline_opt_ = (stopline_arc_coords.length - object_arc_coords.length);
}

bool ObjectInfo::can_stop_before_stopline(const double brake_deceleration) const
{
  if (!dist_to_stopline_opt_) {
    return false;
  }
  const double velocity = predicted_object_.kinematics.initial_twist_with_covariance.twist.linear.x;
  const double dist_to_stopline = dist_to_stopline_opt_.value();
  const double braking_distance = (velocity * velocity) / (2.0 * brake_deceleration);
  return dist_to_stopline > braking_distance;
}

bool ObjectInfo::can_stop_before_ego_lane(
  const double brake_deceleration, const double tolerable_overshoot,
  lanelet::ConstLanelet ego_lane) const
{
  if (!dist_to_stopline_opt_ || !stopline_opt_ || !attention_lanelet_opt_) {
    return false;
  }
  const double dist_to_stopline = dist_to_stopline_opt_.value();
  const double velocity = predicted_object_.kinematics.initial_twist_with_covariance.twist.linear.x;
  const double braking_distance = (velocity * velocity) / (2.0 * brake_deceleration);
  if (dist_to_stopline > braking_distance) {
    return false;
  }
  const auto attention_lanelet = attention_lanelet_opt_.value();
  const auto stopline = stopline_opt_.value();
  const auto stopline_p1 = stopline.front();
  const auto stopline_p2 = stopline.back();
  const autoware_utils::Point2d stopline_mid{
    (stopline_p1.x() + stopline_p2.x()) / 2.0, (stopline_p1.y() + stopline_p2.y()) / 2.0};
  const auto attention_lane_end = attention_lanelet.centerline().back();
  const autoware_utils::LineString2d attention_lane_later_part(
    {autoware_utils::Point2d{stopline_mid.x(), stopline_mid.y()},
     autoware_utils::Point2d{attention_lane_end.x(), attention_lane_end.y()}});
  std::vector<autoware_utils::Point2d> ego_collision_points;
  bg::intersection(
    attention_lane_later_part, ego_lane.centerline2d().basicLineString(), ego_collision_points);
  if (ego_collision_points.empty()) {
    return false;
  }
  const auto expected_collision_point = ego_collision_points.front();
  // distance from object expected stop position to collision point
  const double stopline_to_object = -1.0 * dist_to_stopline + braking_distance;
  const double stopline_to_ego_path = std::hypot(
    expected_collision_point.x() - stopline_mid.x(),
    expected_collision_point.y() - stopline_mid.y());
  const double object_to_ego_path = stopline_to_ego_path - stopline_to_object;
  // NOTE: if object_to_ego_path < 0, object passed ego path
  return object_to_ego_path > tolerable_overshoot;
}

bool ObjectInfo::before_stopline_by(const double margin) const
{
  if (!dist_to_stopline_opt_) {
    return false;
  }
  const double dist_to_stopline = dist_to_stopline_opt_.value();
  return dist_to_stopline < margin;
}

std::shared_ptr<ObjectInfo> ObjectInfoManager::registerObject(
  const unique_identifier_msgs::msg::UUID & uuid, const bool belong_attention_area,
  const bool belong_intersection_area, const bool is_parked_vehicle)
{
  if (objects_info_.count(uuid) == 0) {
    auto object = std::make_shared<ObjectInfo>(uuid);
    objects_info_[uuid] = object;
  }
  auto object = objects_info_[uuid];
  if (belong_attention_area) {
    attention_area_objects_.push_back(object);
  } else if (belong_intersection_area) {
    intersection_area_objects_.push_back(object);
  }
  if (is_parked_vehicle) {
    parked_objects_.push_back(object);
  }
  return object;
}

void ObjectInfoManager::registerExistingObject(
  const unique_identifier_msgs::msg::UUID & uuid, const bool belong_attention_area,
  const bool belong_intersection_area, const bool is_parked_vehicle,
  std::shared_ptr<ObjectInfo> object)
{
  objects_info_[uuid] = object;
  if (belong_attention_area) {
    attention_area_objects_.push_back(object);
  } else if (belong_intersection_area) {
    intersection_area_objects_.push_back(object);
  }
  if (is_parked_vehicle) {
    parked_objects_.push_back(object);
  }
}

void ObjectInfoManager::clearObjects()
{
  objects_info_.clear();
  attention_area_objects_.clear();
  intersection_area_objects_.clear();
  parked_objects_.clear();
};

std::vector<std::shared_ptr<ObjectInfo>> ObjectInfoManager::allObjects() const
{
  std::vector<std::shared_ptr<ObjectInfo>> all_objects = attention_area_objects_;
  all_objects.insert(
    all_objects.end(), intersection_area_objects_.begin(), intersection_area_objects_.end());
  all_objects.insert(all_objects.end(), parked_objects_.begin(), parked_objects_.end());
  return all_objects;
}

std::optional<CollisionInterval> findPassageInterval(
  const autoware_perception_msgs::msg::PredictedPath & predicted_path,
  const autoware_perception_msgs::msg::Shape & shape, const lanelet::BasicPolygon2d & ego_lane_poly)
{
  const auto first_itr = std::adjacent_find(
    predicted_path.path.cbegin(), predicted_path.path.cend(), [&](const auto & a, const auto & b) {
      return bg::intersects(ego_lane_poly, util::createOneStepPolygon(a, b, shape));
    });
  if (first_itr == predicted_path.path.cend()) {
    // even the predicted path end does not collide with the beginning of ego_lane_poly
    return std::nullopt;
  }
  const auto last_itr = std::adjacent_find(
    predicted_path.path.crbegin(), predicted_path.path.crend(),
    [&](const auto & a, const auto & b) {
      return bg::intersects(ego_lane_poly, util::createOneStepPolygon(a, b, shape));
    });
  if (last_itr == predicted_path.path.crend()) {
    // even the predicted path start does not collide with the end of ego_lane_poly
    return std::nullopt;
  }

  const size_t enter_idx = static_cast<size_t>(first_itr - predicted_path.path.begin());
  const double object_enter_time =
    static_cast<double>(enter_idx) * rclcpp::Duration(predicted_path.time_step).seconds();
  const size_t exit_idx = std::distance(predicted_path.path.begin(), last_itr.base()) - 1;
  const double object_exit_time =
    static_cast<double>(exit_idx) * rclcpp::Duration(predicted_path.time_step).seconds();

  std::vector<geometry_msgs::msg::Pose> path;
  for (const auto & pose : predicted_path.path) {
    path.push_back(pose);
  }
  return CollisionInterval{path, {enter_idx, exit_idx}, {object_enter_time, object_exit_time}};
}

}  // namespace autoware::behavior_velocity_planner
