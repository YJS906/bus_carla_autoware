// Copyright 2026 Autoware contributors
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

#ifndef AUTOWARE__BEHAVIOR_VELOCITY_CROSSWALK_MODULE__OCCUPIED_CROSSWALK_HPP_
#define AUTOWARE__BEHAVIOR_VELOCITY_CROSSWALK_MODULE__OCCUPIED_CROSSWALK_HPP_

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <boost/geometry/algorithms/intersects.hpp>
#include <cmath>
#include <optional>

namespace autoware::behavior_velocity_planner
{
// A jerk-limited forward stop can have no mathematical solution when the bus
// is already stationary (including signed wheel-speed noise). Its remaining
// braking distance is zero. This is called only after confirming the same
// stopped vehicle physically blocks the downstream exit.
inline std::optional<double> obstructionBrakingDistance(
  const std::optional<double> & calculated, const double signed_speed)
{
  if (!calculated && std::abs(signed_speed) < 0.01) {
    return 0.0;
  }
  return calculated;
}

template<class CrossingPolygon>
bool pedestrianOccupiesCrosswalk(
  const autoware_perception_msgs::msg::PredictedObject & object, const CrossingPolygon & crossing,
  const double road_z, const double vehicle_height)
{
  using autoware_perception_msgs::msg::ObjectClassification;
  if (object.classification.empty() ||
      object.classification.front().label != ObjectClassification::PEDESTRIAN) {
    return false;
  }
  const auto & p = object.kinematics.initial_pose_with_covariance.pose.position;
  const double half_height = 0.5 * object.shape.dimensions.z;
  return p.z - half_height <= road_z + vehicle_height && p.z + half_height >= road_z &&
         boost::geometry::intersects(autoware_utils::to_polygon2d(object), crossing);
}
}  // namespace autoware::behavior_velocity_planner
#endif
