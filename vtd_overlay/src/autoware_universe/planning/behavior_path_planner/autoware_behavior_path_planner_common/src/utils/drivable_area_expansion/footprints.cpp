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

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/footprints.hpp"

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/parameters.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp"

#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <tf2/utils.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <set>

#include <boost/geometry/strategies/transform/matrix_transformers.hpp>

namespace autoware::behavior_path_planner::drivable_area_expansion
{
Polygon2d translate_polygon(const Polygon2d & polygon, const double x, const double y)
{
  Polygon2d translated_polygon;
  const boost::geometry::strategy::transform::translate_transformer<double, 2, 2> translation(x, y);
  boost::geometry::transform(polygon, translated_polygon, translation);
  return translated_polygon;
}

Polygon2d create_footprint(const geometry_msgs::msg::Pose & pose, const Polygon2d & base_footprint)
{
  const auto angle = tf2::getYaw(pose.orientation);
  return translate_polygon(
    autoware_utils::rotate_polygon(base_footprint, angle), pose.position.x, pose.position.y);
}

namespace
{
using HeightInterval = std::pair<double, double>;

std::optional<double> rotated_z(
  const geometry_msgs::msg::Pose & pose, const double x, const double y, const double z)
{
  const auto & q = pose.orientation;
  const double n = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (!std::isfinite(n) || n < 1e-12) return std::nullopt;
  const double value = pose.position.z +
    2.0*(q.x*q.z-q.w*q.y)/n*x + 2.0*(q.y*q.z+q.w*q.x)/n*y +
    (1.0-2.0*(q.x*q.x+q.y*q.y)/n)*z;
  return std::isfinite(value) ? std::optional<double>{value} : std::nullopt;
}

bool vertically_separated(
  const autoware_perception_msgs::msg::PredictedObject & object,
  const DrivableAreaExpansionParameters & params, const geometry_msgs::msg::Pose & ego,
  const std::vector<geometry_msgs::msg::Pose> & path,
  const std::array<double, 36> & covariance)
{
  const auto & v = params.vehicle_info;
  if (path.empty() || !std::isfinite(covariance[14]) || covariance[14] < 0.0 ||
      !(v.vehicle_length_m > 0.0) || !(v.vehicle_width_m > 0.0) ||
      !(v.vehicle_height_m > 0.0)) return false;
  const double cx = (v.min_longitudinal_offset_m + v.max_longitudinal_offset_m)/2.0;
  const double cy = (v.min_lateral_offset_m + v.max_lateral_offset_m)/2.0;
  const double cz = (v.min_height_offset_m + v.max_height_offset_m)/2.0;
  // The sphere encloses the complete physical body at the supplied attitude.
  // Evaluate the entire path segment by segment, including later ramps.
  const double radius = 0.5*std::hypot(v.vehicle_length_m,v.vehicle_width_m,v.vehicle_height_m);
  const double padding = 3.0*std::sqrt(covariance[14]);
  if (!std::isfinite(radius) || !std::isfinite(padding)) return false;
  const auto & k = object.kinematics;
  const auto & size = object.shape.dimensions;
  if (!(size.x > 0.0) || !(size.y > 0.0) || !(size.z > 0.0)) return false;
  for (const auto i : {14,21,28,35}) {
    if (!std::isfinite(k.initial_pose_with_covariance.covariance[i]) ||
        k.initial_pose_with_covariance.covariance[i] < 0.0) return false;
  }
  const double velocity_variance = k.initial_twist_with_covariance.covariance[14];
  if (!std::isfinite(velocity_variance) || velocity_variance < 0.0) return false;
  const auto & velocity = k.initial_twist_with_covariance.twist.linear;
  const double speed = std::hypot(velocity.x,velocity.y,velocity.z);
  using Classification = autoware_perception_msgs::msg::ObjectClassification;
  const bool near_term_class = std::any_of(
    object.classification.begin(), object.classification.end(), [](const auto & c) {
      return c.probability > 0.5 && (c.label == Classification::CAR ||
        c.label == Classification::TRUCK || c.label == Classification::BUS ||
        c.label == Classification::TRAILER || c.label == Classification::PEDESTRIAN);
    });
  // Match the existing XY geometry horizon exactly; other collision modules
  // still receive every original prediction. Every consumed branch counts,
  // without confidence pruning. A possible ramp connection retains exclusion.
  double horizon = 3.0;
  for (const auto & prediction : k.predicted_paths) {
    const double dt = prediction.time_step.sec + prediction.time_step.nanosec*1e-9;
    if (!(dt > 0.0) || prediction.path.empty()) return false;
    if (!near_term_class) horizon = std::max(horizon,dt*(prediction.path.size()-1));
  }
  const auto & c = k.initial_pose_with_covariance.covariance;
  const double uncertainty = 3.0*std::sqrt(c[14]) +
    3.0*speed*horizon*std::sqrt(c[21]+c[28]+c[35]) +
    3.0*horizon*std::sqrt(velocity_variance);
  const double object_radius = 0.5*std::hypot(size.x,size.y,size.z) + uncertainty;
  if (!std::isfinite(object_radius)) return false;
  HeightInterval object_range{std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity()};
  const auto include_object = [&](const double z) {
    if (!std::isfinite(z)) return false;
    object_range.first = std::min(object_range.first,z-object_radius);
    object_range.second = std::max(object_range.second,z+object_radius);
    return true;
  };
  const auto & initial = k.initial_pose_with_covariance.pose;
  const auto projected = rotated_z(initial,horizon*velocity.x,horizon*velocity.y,horizon*velocity.z);
  if (!projected || !include_object(initial.position.z) || !include_object(*projected)) return false;
  // Enclose every consumed branch and the constant-velocity sweep in XY.
  // The broad phase deliberately includes a wide road corridor in addition
  // to the two vehicle bodies and configured lateral expansion.
  double travel = speed * horizon;
  for (const auto & prediction : k.predicted_paths) {
    const double dt = prediction.time_step.sec + prediction.time_step.nanosec*1e-9;
    for (size_t i = 0; i < prediction.path.size(); ++i) {
      if (near_term_class && i*dt > horizon) break;
      const auto & p = prediction.path[i].position;
      const double offset = std::hypot(p.x - initial.position.x, p.y - initial.position.y);
      if (!std::isfinite(offset) || !include_object(p.z)) return false;
      travel = std::max(travel, offset);
    }
  }
  const auto & margins = params.object_exclusion;
  const double xy_radius = travel + object_radius + std::hypot(cx, cy) + radius +
    std::hypot(std::max(std::abs(margins.front_offset), std::abs(margins.rear_offset)),
               std::max(std::abs(margins.left_offset), std::abs(margins.right_offset))) +
    std::abs(params.max_expansion_distance) + 50.0;
  if (!std::isfinite(xy_radius)) return false;
  const auto * previous = &ego;
  auto previous_z = rotated_z(ego, cx, cy, cz);
  if (!previous_z) return false;
  bool local_segment = false;
  for (const auto & next : path) {
    const auto z = rotated_z(next, cx, cy, cz);
    if (!z) return false;
    const auto & a = previous->position;
    const auto & b = next.position;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double ox = initial.position.x - a.x, oy = initial.position.y - a.y;
    const double length2 = dx * dx + dy * dy;
    if (!std::isfinite(length2) || !std::isfinite(ox) || !std::isfinite(oy)) return false;
    const double t = length2 > 0 ? std::clamp((dx * ox + dy * oy) / length2, 0., 1.) : 0.;
    if (std::hypot(ox - t * dx, oy - t * dy) <= xy_radius) {
      // Include BOTH endpoints, even if the interior alone crosses the disk.
      // A ramp into a shared vertical envelope keeps the original exclusion.
      local_segment = true;
      if (object_range.second >= std::min(*previous_z, *z) - radius - padding &&
          object_range.first <= std::max(*previous_z, *z) + radius + padding) return false;
    }
    previous = &next;
    previous_z = z;
  }
  return local_segment;
}

struct PathProjection
{
  double arc{};
  double distance{std::numeric_limits<double>::infinity()};
  double yaw{};
};

PathProjection project_on_path(
  const double x, const double y, const std::vector<geometry_msgs::msg::Pose> & path)
{
  PathProjection result;
  double arc = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    const auto & a = path[i - 1].position;
    const auto & b = path[i].position;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (length < 1e-6) continue;
    const double t = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / (length * length), 0.0, 1.0);
    const double distance = std::hypot(x - a.x - t * dx, y - a.y - t * dy);
    if (distance < result.distance) result = {arc + t * length, distance, std::atan2(dy, dx)};
    arc += length;
  }
  return result;
}

bool is_separated_follower(
  const geometry_msgs::msg::Pose & pose, const Polygon2d & current_footprint,
  const geometry_msgs::msg::Pose & ego_pose,
  const std::vector<geometry_msgs::msg::Pose> & path,
  const DrivableAreaExpansionParameters & params)
{
  if (path.size() < 2 || params.vehicle_info.vehicle_width_m <= 0) return false;
  const auto object = project_on_path(pose.position.x, pose.position.y, path);
  const auto ego = project_on_path(ego_pose.position.x, ego_pose.position.y, path);
  // Match the heading of the road at the following vehicle, not ego's turning
  // heading. A parallel vehicle in a neighboring lane can also be fully behind
  // ego; its merge risk is checked by the unchanged temporal/RSS planners.
  // Oncoming and crossing headings never qualify for this historical exception.
  if (std::cos(tf2::getYaw(pose.orientation) - object.yaw) < std::cos(M_PI / 6.0)) return false;
  for (const auto & vertex : current_footprint.outer()) {
    const auto point = project_on_path(vertex.x(), vertex.y(), path);
    if (point.arc >= ego.arc - params.vehicle_info.rear_overhang_m) return false;
  }
  return true;
}

MultiPolygon2d create_object_footprints_impl(
  const autoware_perception_msgs::msg::PredictedObjects & objects,
  const DrivableAreaExpansionParameters & params, const geometry_msgs::msg::Pose * ego_pose,
  const std::vector<geometry_msgs::msg::Pose> & path_poses,
  const std::array<double, 36> * ego_covariance = nullptr)

{
  using behavior_path_planner::utils::path_safety_checker::filter::velocity_filter;

  MultiPolygon2d footprints;
  if (!params.object_exclusion.exclude_dynamic && !params.object_exclusion.exclude_static) {
    return footprints;
  }

  auto get_base_footprint = [&](const auto & object) {
    const auto front = object.shape.dimensions.x / 2 + params.object_exclusion.front_offset;
    const auto rear = -object.shape.dimensions.x / 2 - params.object_exclusion.rear_offset;
    const auto left = object.shape.dimensions.y / 2 + params.object_exclusion.left_offset;
    const auto right = -object.shape.dimensions.y / 2 - params.object_exclusion.right_offset;
    Polygon2d footprint;
    footprint.outer() = {
      Point2d{front, left}, Point2d{front, right}, Point2d{rear, right}, Point2d{rear, left},
      Point2d{front, left}};
    return footprint;
  };

  for (const auto & object : objects.objects) {
    if (ego_pose && ego_covariance &&
        vertically_separated(object,params,*ego_pose,path_poses,*ego_covariance)) continue;
    const auto base_footprint = get_base_footprint(object);
    // Prediction branches often share identical poses (especially a stationary
    // vehicle or the common prefix before a junction). The geometric exclusion
    // is a union, so an exactly repeated pose adds no protected space. Retain
    // every distinct pose, without rounding, confidence filtering or changing
    // the original prediction message consumed by temporal collision checks.
    std::set<std::array<double, 7>> seen_poses;
    const auto append_footprint = [&](const geometry_msgs::msg::Pose & pose) {
      const auto & p = pose.position;
      const auto & q = pose.orientation;
      const std::array<double, 7> key{p.x, p.y, p.z, q.x, q.y, q.z, q.w};
      const bool finite = std::all_of(key.begin(), key.end(), [](double v) { return std::isfinite(v); });
      if (!finite || seen_poses.insert(key).second) {
        footprints.push_back(create_footprint(pose, base_footprint));
      }
    };
    if (params.object_exclusion.exclude_dynamic) {
      using Classification = autoware_perception_msgs::msg::ObjectClassification;
      const bool road_vehicle = std::any_of(
        object.classification.begin(), object.classification.end(), [](const auto & c) {
          return c.probability > 0.5 && (c.label == Classification::CAR ||
            c.label == Classification::TRUCK || c.label == Classification::BUS ||
            c.label == Classification::TRAILER);
        });
      const bool pedestrian = std::any_of(
        object.classification.begin(), object.classification.end(), [](const auto & c) {
          return c.probability > 0.5 && c.label == Classification::PEDESTRIAN;
        });
      if (ego_pose) {
        const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
        const auto current = create_footprint(pose, base_footprint);
        if (road_vehicle && is_separated_follower(pose, current, *ego_pose, path_poses, params)) {
          // This car is behind the entire rear safety envelope. Letting it narrow
          // the historical road corridor makes the optimizer rewrite the path
          // already driven by ego. Keep its current shape and full predictions
          // in the original object message for collision/RSS checks instead.
          continue;
        }
        append_footprint(pose);  // includes the full existing safety margins
        const auto & velocity = object.kinematics.initial_twist_with_covariance.twist.linear;
        const bool stationary_hypothesis = pedestrian &&
          velocity.x == 0.0 && velocity.y == 0.0 && velocity.z == 0.0 &&
          std::any_of(object.kinematics.predicted_paths.begin(),
            object.kinematics.predicted_paths.end(), [&](const auto & prediction) {
              return prediction.path.size() >= 2 && prediction.confidence > 0.0 &&
                std::all_of(prediction.path.begin(), prediction.path.end(),
                  [&](const auto & predicted) { return predicted.position == pose.position; });
            });
        if (stationary_hypothesis) {
          for (const auto & prediction : object.kinematics.predicted_paths) {
            for (const auto & predicted : prediction.path) {
              // Preserve rotations at the occupied location too; quaternion
              // normalization in prediction can differ at machine precision.
              if (predicted.position == pose.position) append_footprint(predicted);
            }
          }
          // A measured stationary pedestrian with a stationary hypothesis can
          // also have alternative walking branches. Those future alternatives
          // are not simultaneous fixed road obstructions: carving their union
          // can make a physically clear corridor narrower than the bus forever.
          // Preserve the complete current body and margins here. The original
          // message, including every walking hypothesis, remains unchanged for
          // crosswalk yielding and temporal collision checks. Moving objects or
          // predictions without a stationary hypothesis retain their envelope.
          continue;
        }
      }
      for (const auto & path : object.kinematics.predicted_paths) {
        const double step = path.time_step.sec + path.time_step.nanosec * 1e-9;
        for (size_t i = 0; i < path.path.size(); ++i) {
          // Road geometry is a near-term envelope, not the union of every
          // possible junction branch over the full prediction horizon.
          // Temporal collision/RSS modules still receive the original message.
          // A pedestrian's distant alternative route must not carve a timeless
          // obstacle through ego's current footprint either. Current geometry
          // and all near-term poses retain their full margins. Crosswalk and
          // collision modules still receive every original future branch.
          // Unknown classes and invalid time steps stay conservative.
          constexpr double geometry_prediction_horizon = 3.0;
          if (ego_pose && (road_vehicle || pedestrian) && step > 0.0 &&
              i * step > geometry_prediction_horizon) break;
          append_footprint(path.path[i]);
        }
      }
      continue;
    }

    if (
      params.object_exclusion.exclude_static &&
      velocity_filter(
        object.kinematics.initial_twist_with_covariance.twist,
        -std::numeric_limits<double>::epsilon(), params.object_exclusion.stopped_obj_vel_th)) {
      footprints.push_back(
        create_footprint(object.kinematics.initial_pose_with_covariance.pose, base_footprint));
    }
  }
  return footprints;
}
}  // namespace

MultiPolygon2d create_object_footprints(
  const autoware_perception_msgs::msg::PredictedObjects & objects,
  const DrivableAreaExpansionParameters & params)
{
  return create_object_footprints_impl(objects, params, nullptr, {});
}

MultiPolygon2d create_object_footprints(
  const autoware_perception_msgs::msg::PredictedObjects & objects,
  const DrivableAreaExpansionParameters & params, const geometry_msgs::msg::Pose & ego_pose,
  const std::vector<geometry_msgs::msg::Pose> & path_poses)
{
  return create_object_footprints_impl(objects, params, &ego_pose, path_poses);
}

MultiPolygon2d create_object_footprints(
  const autoware_perception_msgs::msg::PredictedObjects & objects,
  const DrivableAreaExpansionParameters & params, const geometry_msgs::msg::Pose & ego_pose,
  const std::vector<geometry_msgs::msg::Pose> & path_poses,
  const std::array<double, 36> & ego_covariance)
{
  return create_object_footprints_impl(objects, params, &ego_pose, path_poses, &ego_covariance);
}
}  // namespace autoware::behavior_path_planner::drivable_area_expansion
