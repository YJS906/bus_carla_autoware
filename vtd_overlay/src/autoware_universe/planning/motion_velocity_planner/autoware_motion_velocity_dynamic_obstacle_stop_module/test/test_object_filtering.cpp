// Copyright 2024 TIER IV, Inc.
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

#include "../src/object_filtering.hpp"
#include "../src/collision.hpp"
#include "../src/footprint.hpp"
#include "../src/height.hpp"
#include "../src/object_stop_decision.hpp"

#include <autoware/motion_velocity_planner_common/planner_data.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <autoware_perception_msgs/msg/detail/object_classification__struct.hpp>
#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/predicted_path.hpp>
#include <autoware_planning_msgs/msg/trajectory_point.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <boost/geometry/algorithms/covered_by.hpp>
#include <limits>
#include <gtest/gtest.h>
#include <lanelet2_core/geometry/LineString.h>

#include <vector>

TEST(TestObjectFiltering, isVehicle)
{
  using autoware::motion_velocity_planner::dynamic_obstacle_stop::is_vehicle;
  using autoware_perception_msgs::msg::ObjectClassification;
  autoware_perception_msgs::msg::PredictedObject object;
  EXPECT_NO_THROW(is_vehicle(object));
  ObjectClassification classification;
  object.classification = {};
  EXPECT_FALSE(is_vehicle(object));
  classification.label = ObjectClassification::PEDESTRIAN;
  object.classification.push_back(classification);
  EXPECT_FALSE(is_vehicle(object));
  classification.label = ObjectClassification::UNKNOWN;
  object.classification.push_back(classification);
  EXPECT_TRUE(is_vehicle(object));
  classification.label = ObjectClassification::TRAILER;
  object.classification.push_back(classification);
  EXPECT_TRUE(is_vehicle(object));
  object.classification.clear();
  for (const auto label :
       {ObjectClassification::UNKNOWN, ObjectClassification::CAR, ObjectClassification::BUS,
        ObjectClassification::BICYCLE,
        ObjectClassification::TRUCK, ObjectClassification::TRAILER,
        ObjectClassification::MOTORCYCLE}) {
    classification.label = label;
    object.classification = {classification};
    EXPECT_TRUE(is_vehicle(object));
  }
}

TEST(TestObjectFiltering, isInRange)
{
  using autoware::motion_velocity_planner::dynamic_obstacle_stop::is_in_range;
  autoware_perception_msgs::msg::PredictedObject object;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::TrajectoryPoints ego_trajectory;
  autoware_planning_msgs::msg::TrajectoryPoint trajectory_p;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::PlannerParam params;
  EXPECT_NO_THROW(is_in_range(object, ego_trajectory, params, {}));
  trajectory_p.pose.position.y = 0.0;
  for (auto x = -10.0; x <= 10.0; x += 1.0) {
    trajectory_p.pose.position.x = x;
    ego_trajectory.push_back(trajectory_p);
  }
  // object 4m from the ego trajectory
  object.kinematics.initial_pose_with_covariance.pose.position.x = 0.0;
  object.kinematics.initial_pose_with_covariance.pose.position.y = 4.0;
  object.shape.dimensions.y = 2.0;
  params.minimum_object_distance_from_ego_trajectory = 1.0;
  params.ego_lateral_offset = 1.0;
  double hysteresis = 0.0;
  EXPECT_FALSE(is_in_range(object, ego_trajectory, params, hysteresis));
  // object 3m from the ego trajectory
  object.kinematics.initial_pose_with_covariance.pose.position.y = 3.0;
  EXPECT_TRUE(is_in_range(object, ego_trajectory, params, hysteresis));
  hysteresis = 1.0;
  EXPECT_TRUE(is_in_range(object, ego_trajectory, params, hysteresis));
  // object 2m from the ego trajectory
  object.kinematics.initial_pose_with_covariance.pose.position.y = 2.0;
  hysteresis = 0.0;
  EXPECT_TRUE(is_in_range(object, ego_trajectory, params, hysteresis));
  hysteresis = 1.0;
  EXPECT_TRUE(is_in_range(object, ego_trajectory, params, hysteresis));
  // object exactly on the trajectory
  object.kinematics.initial_pose_with_covariance.pose.position.y = 0.0;
  for (auto ego_lat_offset = 0.1; ego_lat_offset < 2.0; ego_lat_offset += 0.1) {
    for (auto object_width = 0.1; object_width < 2.0; object_width += 0.1) {
      for (auto min_dist = 0.1; min_dist < 2.0; min_dist += 0.1) {
        for (hysteresis = 0.1; hysteresis < 2.0; hysteresis += 0.1) {
          params.ego_lateral_offset = ego_lat_offset;
          object.shape.dimensions.y = object_width;
          params.minimum_object_distance_from_ego_trajectory = min_dist;
          EXPECT_TRUE(is_in_range(object, ego_trajectory, params, hysteresis));
        }
      }
    }
  }
}

TEST(TestObjectFiltering, isNotTooClose)
{
  using autoware::motion_velocity_planner::dynamic_obstacle_stop::is_not_too_close;
  autoware_perception_msgs::msg::PredictedObject object;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::EgoData ego_data;
  EXPECT_NO_THROW(is_not_too_close(object, ego_data, {}));

  double ego_longitudinal_offset = 1.0;
  ego_data.longitudinal_offset_to_first_trajectory_idx = 0.0;
  ego_data.pose.position.x = 0.0;
  ego_data.pose.position.y = 0.0;
  autoware_planning_msgs::msg::TrajectoryPoint trajectory_p;
  trajectory_p.pose.position.y = 0.0;
  for (auto x = -10.0; x <= 10.0; x += 1.0) {
    trajectory_p.pose.position.x = x;
    ego_data.trajectory.push_back(trajectory_p);
  }
  object.shape.dimensions.x = 2.0;
  object.kinematics.initial_pose_with_covariance.pose.position.y = 2.0;
  // object ego with 1m offset = too close if poses are within 2m of arc length
  for (auto obj_x = -2.0; obj_x <= 2.0; obj_x += 0.1) {
    object.kinematics.initial_pose_with_covariance.pose.position.x = obj_x;
    EXPECT_FALSE(is_not_too_close(object, ego_data, ego_longitudinal_offset));
  }
  for (auto obj_x = -2.1; obj_x >= -10.0; obj_x -= 0.1) {
    object.kinematics.initial_pose_with_covariance.pose.position.x = obj_x;
    EXPECT_TRUE(is_not_too_close(object, ego_data, ego_longitudinal_offset));
  }
  for (auto obj_x = 2.1; obj_x <= 10.0; obj_x += 0.1) {
    object.kinematics.initial_pose_with_covariance.pose.position.x = obj_x;
    EXPECT_TRUE(is_not_too_close(object, ego_data, ego_longitudinal_offset));
  }
}

TEST(TestObjectFiltering, isUnavoidable)
{
  using autoware::motion_velocity_planner::dynamic_obstacle_stop::is_unavoidable;
  autoware_perception_msgs::msg::PredictedObject object;
  geometry_msgs::msg::Pose ego_pose;
  std::optional<geometry_msgs::msg::Pose> ego_earliest_stop_pose;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::PlannerParam params;
  EXPECT_NO_THROW(is_unavoidable(object, ego_pose, ego_earliest_stop_pose, params));

  params.ego_lateral_offset = 1.0;
  params.hysteresis = 0.0;

  object.kinematics.initial_pose_with_covariance.pose.position.x = 5.0;
  object.kinematics.initial_pose_with_covariance.pose.position.y = 0.0;
  object.shape.dimensions.y = 2.0;

  ego_pose.position.x = 0.0;
  ego_pose.position.y = 0.0;
  // ego and object heading in the same direction -> not unavoidable
  for (auto ego_yaw = -0.4; ego_yaw <= 0.4; ego_yaw += 0.1) {
    ego_pose.orientation = autoware_utils::create_quaternion_from_yaw(ego_yaw);
    for (auto obj_yaw = -0.4; obj_yaw <= 0.4; obj_yaw += 0.1) {
      object.kinematics.initial_pose_with_covariance.pose.orientation =
        autoware_utils::create_quaternion_from_yaw(obj_yaw);
      EXPECT_FALSE(is_unavoidable(object, ego_pose, ego_earliest_stop_pose, params));
    }
  }
  // ego and object heading in opposite direction -> unavoidable
  for (auto ego_yaw = -0.4; ego_yaw <= 0.4; ego_yaw += 0.1) {
    ego_pose.orientation = autoware_utils::create_quaternion_from_yaw(ego_yaw);
    object.kinematics.initial_pose_with_covariance.pose.orientation =
      autoware_utils::create_quaternion_from_yaw(ego_yaw + M_PI);
    EXPECT_TRUE(is_unavoidable(object, ego_pose, ego_earliest_stop_pose, params));
  }

  // shift the object : even if they drive in opposite direction they are no longer aligned
  object.kinematics.initial_pose_with_covariance.pose.position.x = 5.0;
  object.kinematics.initial_pose_with_covariance.pose.position.y = 5.0;
  for (auto ego_yaw = -0.4; ego_yaw <= 0.4; ego_yaw += 0.1) {
    ego_pose.orientation = autoware_utils::create_quaternion_from_yaw(ego_yaw);
    object.kinematics.initial_pose_with_covariance.pose.orientation =
      autoware_utils::create_quaternion_from_yaw(ego_yaw + M_PI);
    EXPECT_FALSE(is_unavoidable(object, ego_pose, ego_earliest_stop_pose, params));
  }

  // perpendicular case
  object.kinematics.initial_pose_with_covariance.pose.orientation =
    autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  ego_pose.orientation = autoware_utils::create_quaternion_from_yaw(0.0);
  EXPECT_FALSE(is_unavoidable(object, ego_pose, ego_earliest_stop_pose, params));
  // with earliest stop pose away from the object path -> no collision
  ego_earliest_stop_pose.emplace();
  ego_earliest_stop_pose->position.x = 2.0;
  ego_earliest_stop_pose->position.y = 0.0;
  EXPECT_FALSE(is_unavoidable(object, ego_pose, ego_earliest_stop_pose, params));
  // with earliest stop pose in on the object path (including the ego and object sizes) -> collision
  for (auto x = 3.1; x < 7.0; x += 0.1) {
    ego_earliest_stop_pose->position.x = x;
    EXPECT_TRUE(is_unavoidable(object, ego_pose, ego_earliest_stop_pose, params));
  }
}

TEST(TestObjectFiltering, filterPredictedObjects)
{
  using autoware::motion_velocity_planner::dynamic_obstacle_stop::filter_predicted_objects;
  std::vector<std::shared_ptr<autoware::motion_velocity_planner::PlannerData::Object>> objects;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::EgoData ego_data;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::PlannerParam params;
  double hysteresis{};
  EXPECT_NO_THROW(filter_predicted_objects(objects, ego_data, params, hysteresis));
}

TEST(TestObjectFiltering, includesApproachingCrossingFootprintBeforeCurrentLateralRange)
{
  using autoware::motion_velocity_planner::dynamic_obstacle_stop::is_in_range;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::TrajectoryPoints trajectory;
  for (double x = -50.0; x <= 50.0; x += 1.0) {
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.pose.position.x = x;
    point.pose.orientation.w = 1.0;
    trajectory.push_back(point);
  }
  autoware::motion_velocity_planner::dynamic_obstacle_stop::PlannerParam params;
  params.minimum_object_distance_from_ego_trajectory = 1.0;
  params.ego_lateral_offset = 2.0;
  params.time_horizon = 5.0;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.0;
  object.shape.dimensions.y = 2.0;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = 10.0;
  pose.position.y = 15.0;
  object.kinematics.initial_twist_with_covariance.twist.linear.x = 3.0;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  EXPECT_TRUE(is_in_range(object, trajectory, params, 0.0));
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  EXPECT_FALSE(is_in_range(object, trajectory, params, 0.0));
  pose.orientation = autoware_utils::create_quaternion_from_yaw(0.0);
  EXPECT_FALSE(is_in_range(object, trajectory, params, 0.0));
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  params.time_horizon = 1.0;
  EXPECT_FALSE(is_in_range(object, trajectory, params, 0.0));
  pose.position.y = 2.0;
  EXPECT_TRUE(is_in_range(object, trajectory, params, 0.0));
}

TEST(TestObjectFiltering, lateralCrossingIsNotDiscardedByLongitudinalProximity)
{
  using autoware::motion_velocity_planner::dynamic_obstacle_stop::is_laterally_separated_crossing;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::EgoData ego;
  ego.pose.orientation.w = 1.0;
  autoware::motion_velocity_planner::dynamic_obstacle_stop::PlannerParam params;
  params.ego_lateral_offset = 2.0;
  params.hysteresis = 1.0;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.0;
  object.shape.dimensions.y = 2.0;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = 0.0;
  pose.position.y = 10.0;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  EXPECT_TRUE(is_laterally_separated_crossing(object, ego, params));
  pose.position.y = 3.0;
  EXPECT_FALSE(is_laterally_separated_crossing(object, ego, params));
  pose.position.y = 10.0;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(0.0);
  EXPECT_FALSE(is_laterally_separated_crossing(object, ego, params));
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI);
  EXPECT_FALSE(is_laterally_separated_crossing(object, ego, params));
}

TEST(TestObjectFiltering, imminentCrossingConfirmsImmediatelyAndKeepsReleaseDelay)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  ObjectStopDecisionMap objects;
  PlannerParam params;
  params.add_duration_buffer = 0.5;
  params.remove_duration_buffer = 1.0;
  TrajectoryPoints trajectory;
  for (double x = 0.0; x <= 20.0; x += 1.0) {
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.pose.position.x = x;
    point.pose.orientation.w = 1.0;
    trajectory.push_back(point);
  }
  Collision normal, imminent;
  normal.object_uuid = "normal";
  normal.point.x = 10.0;
  imminent.object_uuid = "crossing";
  imminent.point.x = 5.0;
  update_object_map(objects, {normal, imminent}, rclcpp::Time(10, 0), trajectory, params, {"crossing"});
  EXPECT_FALSE(objects.at("normal").should_be_avoided());
  EXPECT_TRUE(objects.at("crossing").should_be_avoided());
  update_object_map(objects, {normal, imminent}, rclcpp::Time(10, 500000000), trajectory, params);
  EXPECT_TRUE(objects.at("normal").should_be_avoided());
  EXPECT_TRUE(objects.at("crossing").should_be_avoided());
  update_object_map(objects, {}, rclcpp::Time(11, 400000000), trajectory, params);
  EXPECT_TRUE(objects.at("normal").should_be_avoided());
  EXPECT_TRUE(objects.at("crossing").should_be_avoided());
  update_object_map(objects, {}, rclcpp::Time(11, 500000000), trajectory, params);
  EXPECT_TRUE(objects.empty());
}


TEST(TestObjectStopDecision, approachingVehicleReservesBrakingTime)
{
  using autoware::motion_velocity_planner::dynamic_obstacle_stop::approaching_stop_margin;
  EXPECT_DOUBLE_EQ(approaching_stop_margin(3., 0., -3., -2., 1., 5., .5), 0.);
  EXPECT_DOUBLE_EQ(approaching_stop_margin(0., 0., -3., -2., 1., -5., .5), 0.);
  const auto reserve = approaching_stop_margin(3., 0., -3., -2., 1., -5., .5);
  EXPECT_GT(reserve, 5. * (3. / 3. + .5));
  EXPECT_GT(approaching_stop_margin(3., 1., -3., -2., 1., -5., .5), reserve);
  EXPECT_GT(approaching_stop_margin(6., 0., -3., -2., 1., -5., .5), reserve);
  EXPECT_GT(approaching_stop_margin(3., 0., -3., -1., 1., -5., .5), reserve);
  EXPECT_NEAR(approaching_stop_margin(3., 0., -3., -2., 1., -10., .5), 2. * reserve, 1e-10);
}


TEST(TestObjectStopDecision, tracksApproachingCollisionPointWithoutWeakeningMemory)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  TrajectoryPoints trajectory;
  for (int x = -10; x <= 100; ++x) {
    autoware_planning_msgs::msg::TrajectoryPoint p;
    p.pose.position.x = x;
    p.pose.orientation.w = 1.;
    trajectory.push_back(p);
  }
  PlannerParam params{};
  params.add_duration_buffer = 0.;
  params.remove_duration_buffer = 1.;
  ObjectStopDecisionMap decisions;
  Collision collision; collision.object_uuid = "approaching"; collision.point.x = 50.;
  update_object_map(decisions, {collision}, rclcpp::Time(0, 0, RCL_ROS_TIME), trajectory, params);
  collision.point.x = 46.;
  update_object_map(decisions, {collision}, rclcpp::Time(0, 200000000, RCL_ROS_TIME), trajectory, params);
  EXPECT_NEAR(decisions.at("approaching").collision_approach_speed, 20., 1e-8);
  collision.point.x = 48.;
  update_object_map(decisions, {collision}, rclcpp::Time(0, 400000000, RCL_ROS_TIME), trajectory, params);
  EXPECT_DOUBLE_EQ(decisions.at("approaching").collision_point.x, 46.);
  EXPECT_NEAR(decisions.at("approaching").collision_approach_speed, 20., 1e-8);
  EXPECT_TRUE(decisions.at("approaching").should_be_avoided());
  update_object_map(decisions, {}, rclcpp::Time(1, 500000000, RCL_ROS_TIME), trajectory, params);
  EXPECT_TRUE(decisions.empty());
}


TEST(TestObjectFiltering, directApproachRequiresCurrentForwardCorridor)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  EgoData ego;
  ego.pose.orientation.w = 1.;
  PlannerParam params{};
  params.ego_lateral_offset = 2.1;
  params.extra_object_width = 1.;
  params.hysteresis = 1.;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.8;
  object.shape.dimensions.y = 2.2;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = 40.;
  pose.position.y = 4.1;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI);
  EXPECT_TRUE(is_directly_approaching(object, ego, params));
  pose.position.x = -40.;
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
  pose.position.x = 40.;
  pose.position.y = 28.;
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
  pose.position.y = 4.1;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(2.0 * M_PI / 3.0);
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
  pose.orientation = autoware_utils::create_quaternion_from_yaw(0.);
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
}


TEST(TestObjectFiltering, crossingApproachMustReachCurrentBusFootprint)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  EgoData ego;
  ego.pose.orientation.w = 1.;
  PlannerParam params{};
  params.ego_lateral_offset = 2.1;
  params.ego_longitudinal_offset = 7.3;
  params.extra_object_width = 1.;
  params.hysteresis = 1.;
  params.time_horizon = 5.;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.8;
  object.shape.dimensions.y = 2.2;
  object.kinematics.initial_twist_with_covariance.twist.linear.x = 3.;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = 3.;
  pose.position.y = 12.;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  EXPECT_TRUE(is_directly_approaching(object, ego, params));
  pose.position.x = 80.;
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
  pose.position.x = 3.;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
}


TEST(TestObjectFiltering, localPathCorridorRetainsApproachDuringLaneReturn)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  EgoData ego;
  ego.pose.orientation = autoware_utils::create_quaternion_from_yaw(-1.5 * M_PI / 180.0);
  PlannerParam params{};
  params.ego_lateral_offset = 2.1;
  params.extra_object_width = 1.;
  params.hysteresis = 1.;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.8;
  object.shape.dimensions.y = 2.2;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = 55.;
  pose.position.y = 3.9;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI);
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
  ego.trajectory.resize(2);
  ego.trajectory[0].pose.orientation.w = 1.;
  ego.trajectory[1].pose.position.x = 1.;
  ego.trajectory[1].pose.orientation.w = 1.;
  EXPECT_TRUE(is_directly_approaching(object, ego, params));
  pose.position.y = 28.;
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
  pose.position.x = -55.;
  pose.position.y = 3.9;
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
}


TEST(TestObjectFiltering, verticalSeparationUsesWholeBodiesAndFutureTrajectoryHeight)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_longitudinal_offset = 7.306;
  params.ego_lateral_offset = 2.093;
  params.ego_bounding_center.x = 2.170;
  params.ego_bounding_center.z = 2.1265;
  params.ego_bounding_radius = 0.5 * std::hypot(10.273, 4.041, 4.253);
  params.time_horizon = 5.;
  params.extra_object_width = 1.;
  params.hysteresis = 1.;
  EgoData ego;
  ego.pose.orientation.w = 1.;
  // Current localization alone must not decide a future ramp collision.
  ego.pose.position.z = 0.;
  ego.trajectory.resize(2);
  for (auto & point : ego.trajectory) {
    point.pose.position.z = 10.;
    point.pose.orientation.w = 1.;
  }
  ego.trajectory[1].pose.position.x = 1.;
  make_ego_footprint_rtree(ego, params);
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.;
  object.shape.dimensions.y = 2.;
  object.shape.dimensions.z = 1.5;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = 4.;
  pose.position.y = -5.;
  pose.position.z = 0.77;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  object.kinematics.initial_twist_with_covariance.twist.linear.x = 3.;
  const auto collides = [&]() {
    const std::vector<autoware_perception_msgs::msg::PredictedObject> objects{object};
    return !find_collisions(
      ego, objects, make_forward_footprints(objects, params, params.hysteresis), params).empty();
  };
  EXPECT_FALSE(collides());  // Ground road is below the elevated trajectory.
  pose.position.z = 10.77;
  EXPECT_TRUE(collides());   // Identical XY encounter on the same road is retained.
  pose.position.z = 0.77;
  object.kinematics.predicted_paths.resize(1);
  object.kinematics.predicted_paths[0].path.push_back(pose);
  object.kinematics.predicted_paths[0].path.back().position.z = 10.77;
  EXPECT_TRUE(collides());   // A possible future ramp connection is retained.
  object.kinematics.predicted_paths.clear();
  object.shape.dimensions.z = 0.;
  EXPECT_TRUE(collides());   // Unknown physical height cannot remove a stop.
  object.shape.dimensions.z = 1.5;
  object.kinematics.initial_pose_with_covariance.covariance[14] = -1.;
  EXPECT_TRUE(collides());   // Unknown vertical uncertainty cannot remove a stop.
}

TEST(TestObjectFiltering, verticalIntervalsKeepContactAndUnknownGeometry)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  EXPECT_TRUE(height_ranges_overlap(HeightRange{0., 1.}, HeightRange{1., 2.}));
  EXPECT_FALSE(height_ranges_overlap(HeightRange{0., 1.}, HeightRange{1.01, 2.}));
  EXPECT_TRUE(height_ranges_overlap(std::nullopt, HeightRange{10., 20.}));
  geometry_msgs::msg::Pose pose;
  pose.orientation = autoware_utils::create_quaternion_from_rpy(0., M_PI_2, 0.);
  geometry_msgs::msg::Point center;
  center.x = 2.;
  const auto range = sphere_height_range(pose, center, 6., 0.1);
  ASSERT_TRUE(range);
  EXPECT_NEAR(range->first, -8.1, 1e-8);
  EXPECT_NEAR(range->second, 4.1, 1e-8);
}


TEST(TestObjectFiltering, predictedSweepsKeepEveryBranchAndFallback)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_longitudinal_offset = 7.3;
  params.ego_lateral_offset = 2.1;
  params.minimum_object_distance_from_ego_trajectory = 1.;
  params.extra_object_width = 1.;
  params.hysteresis = 1.;
  params.time_horizon = 5.;
  EgoData ego;
  ego.pose.orientation.w = 1.;
  ego.trajectory.resize(31);
  for (size_t i = 0; i < ego.trajectory.size(); ++i) {
    ego.trajectory[i].pose.position.x = i;
    ego.trajectory[i].pose.orientation.w = 1.;
  }
  make_ego_footprint_rtree(ego, params);
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.8;
  object.shape.dimensions.y = 2.2;
  object.shape.dimensions.z = 1.5;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = 10.;
  pose.position.y = 15.;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  object.kinematics.initial_twist_with_covariance.twist.linear.x = 3.;
  const auto collides = [&]() {
    const std::vector<autoware_perception_msgs::msg::PredictedObject> objects{object};
    return !find_collisions(ego, objects,
      make_forward_footprints(objects, params, params.hysteresis), params).empty();
  };
  EXPECT_TRUE(collides());  // Missing prediction keeps the full CV fallback.
  autoware_perception_msgs::msg::PredictedPath curved;
  curved.time_step.sec = 1;
  curved.confidence = 1.;
  const std::vector<std::array<double, 3>> positions{
    {10., 15., -M_PI_2}, {10., 12., -M_PI_4}, {13., 11., 0.},
    {16., 11., 0.}, {19., 11., 0.}, {22., 11., 0.}};
  for (const auto & values : positions) {
    auto point = pose;
    point.position.x = values[0];
    point.position.y = values[1];
    point.orientation = autoware_utils::create_quaternion_from_yaw(values[2]);
    curved.path.push_back(point);
  }
  object.kinematics.predicted_paths = {curved};
  EXPECT_FALSE(collides());  // Complete curve stays clear at unchanged body/buffers.
  auto crossing = curved;
  crossing.confidence = 0.001F;  // A low-confidence collision branch must remain.
  for (size_t i = 0; i < crossing.path.size(); ++i) {
    crossing.path[i] = pose;
    crossing.path[i].position.y -= 3. * i;
  }
  object.kinematics.predicted_paths.push_back(crossing);
  EXPECT_TRUE(collides());
  curved.path.resize(2);
  object.kinematics.predicted_paths = {curved};
  EXPECT_TRUE(collides());  // Partial horizon also retains CV fallback.
  curved.path[0].position.x = std::numeric_limits<double>::quiet_NaN();
  object.kinematics.predicted_paths = {curved};
  EXPECT_TRUE(collides());  // Invalid prediction cannot suppress the original check.

  pose.position.x = -10.;
  pose.position.y = 10.;
  pose.orientation.w = 1.;
  pose.orientation.z = 0.;
  object.kinematics.predicted_paths.clear();
  EXPECT_FALSE(collides());
  EXPECT_FALSE(is_in_range(object, ego.trajectory, params, params.hysteresis));
  autoware_perception_msgs::msg::PredictedPath turn;
  turn.time_step.sec = 1;
  turn.confidence = 1.;
  const std::vector<std::array<double, 3>> turning{
    {-10., 10., 0.}, {-7., 10., 0.}, {-4., 10., -M_PI / 6.},
    {-1., 8., -M_PI / 3.}, {1., 5., -M_PI_2}, {1., 2., -M_PI_2}};
  for (const auto & values : turning) {
    auto point = pose;
    point.position.x = values[0];
    point.position.y = values[1];
    point.orientation = autoware_utils::create_quaternion_from_yaw(values[2]);
    turn.path.push_back(point);
  }
  object.kinematics.predicted_paths = {turn};
  EXPECT_TRUE(is_in_range(object, ego.trajectory, params, params.hysteresis));
  EXPECT_TRUE(collides());  // Turning conflict outside the old straight strip is detected.
}

TEST(TestObjectFiltering, predictedSweepEnclosesRotatingBodyCorners)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.extra_object_width = 1.;
  params.hysteresis = 1.;
  params.time_horizon = 5.;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.8;
  object.shape.dimensions.y = 2.2;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.orientation.w = 1.;
  autoware_perception_msgs::msg::PredictedPath path;
  path.time_step.sec = 5;
  path.path.push_back(pose);
  auto end = pose;
  end.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  path.path.push_back(end);
  object.kinematics.predicted_paths.push_back(path);
  const auto sweeps = make_forward_footprints({object}, params, params.hysteresis);
  for (size_t i = 0; i <= 40; ++i) {
    const auto angle = M_PI_2 * i / 40.;
    for (const auto x : {-2.4, 2.4}) {
      for (const auto y : {-2.6, 2.6}) {
        const autoware_utils::Point2d point(
          x * std::cos(angle) - y * std::sin(angle),
          x * std::sin(angle) + y * std::cos(angle));
        EXPECT_TRUE(std::any_of(sweeps[0].begin(), sweeps[0].end(), [&](const auto & sweep) {
          return boost::geometry::covered_by(point, sweep.polygon);
        }));
      }
    }
  }
}

TEST(TestObjectFiltering, solidContainmentStillProducesCollision)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_longitudinal_offset = 7.3;
  params.ego_lateral_offset = 2.1;
  EgoData ego;
  ego.pose.orientation.w = 1.;
  ego.trajectory.resize(2);
  ego.trajectory[0].pose.orientation.w = 1.;
  ego.trajectory[1].pose.orientation.w = 1.;
  ego.trajectory[1].pose.position.x = 1.;
  make_ego_footprint_rtree(ego, params);
  geometry_msgs::msg::Pose object_pose;
  object_pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  const autoware_utils::Polygon2d enclosing{
    {{-10., -10.}, {-10., 10.}, {20., 10.}, {20., -10.}, {-10., -10.}}, {}};
  EXPECT_TRUE(find_closest_collision_point(ego, object_pose, enclosing));
}
// A vehicle starting across the rear of a long bus must be visible before
// full-body drivable-area checks have to stop the already accelerating bus.
TEST(TestObjectFiltering, AdditionalRearCrossingGuardPreservesFrontPipeline)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_longitudinal_offset = 7.306164827;
  params.ego_rear_offset = 2.9665202;
  params.ego_lateral_offset = 2.092953019;
  params.extra_object_width = 1.0;
  params.hysteresis = 1.0;
  params.time_horizon = 5.0;
  EgoData ego;
  ego.pose.orientation.w = 1.0;
  for (int i = 0; i < 11; ++i) {
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.pose = ego.pose;
    point.pose.position.x = i;
    ego.trajectory.push_back(point);
  }
  make_ego_footprint_rtree(ego, params);
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.0;
  object.shape.dimensions.y = 1.8;
  object.shape.dimensions.z = 1.5;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = -2.5;
  pose.position.y = 7.0;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  object.kinematics.initial_twist_with_covariance.twist.linear.x = 1.2;
  std::vector<autoware_perception_msgs::msg::PredictedObject> objects{object};
  EXPECT_TRUE(is_laterally_separated_crossing(object, ego, params));
  EXPECT_FALSE(is_directly_approaching(object, ego, params));
  EXPECT_TRUE(find_collisions(ego, objects, make_forward_footprints(objects, params, 0.0), params).empty());
  EXPECT_FALSE(find_rear_collisions(ego, objects, make_forward_footprints(objects, params, 0.0), params).empty());
  // A physically separated crossing behind the complete rear remains clear.
  pose.position.x = -8.0;
  objects = {object};
  EXPECT_TRUE(find_rear_collisions(ego, objects, make_forward_footprints(objects, params, 0.0), params).empty());
}

TEST(TestObjectFiltering, RearGuardAppliesExistingStopBufferBeforePhysicalIntersection)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_rear_offset = 3.0;
  params.ego_lateral_offset = 2.0;
  params.time_horizon = 5.0;
  EgoData ego;
  ego.pose.orientation.w = 1.0;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.0;
  object.shape.dimensions.y = 2.0;
  object.shape.dimensions.z = 1.5;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = -4.5;
  pose.position.y = 7.0;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  object.kinematics.initial_twist_with_covariance.twist.linear.x = 1.2;
  std::vector<autoware_perception_msgs::msg::PredictedObject> objects{object};
  auto predictions = make_forward_footprints(objects, params, 0.0);
  EXPECT_TRUE(find_rear_collisions(ego, objects, predictions, params).empty());
  params.stop_distance_buffer = 1.0;
  // The current body gap exceeds 3 m and only the reserve overlaps.
  EXPECT_TRUE(find_rear_collisions(ego, objects, predictions, params).empty());
  pose.position.y = 6.5;
  objects = {object};
  predictions = make_forward_footprints(objects, params, 0.0);
  EXPECT_FALSE(find_rear_collisions(ego, objects, predictions, params).empty());
  pose.position.x = -7.0;
  objects = {object};
  predictions = make_forward_footprints(objects, params, 0.0);
  EXPECT_TRUE(find_rear_collisions(ego, objects, predictions, params).empty());
}

// A parallel oncoming Tesla beside the stopped S04 bus triggered the rear
// guard from a longitudinal stop buffer applied across the lane boundary.
TEST(TestObjectFiltering, OncomingRearReservePreservesSideClearanceAndIntrusions)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_rear_offset = 2.97;
  params.ego_lateral_offset = 2.093;
  params.extra_object_width = 1.0;
  params.stop_distance_buffer = 0.5;
  params.time_horizon = 5.0;
  EgoData ego;
  ego.pose.orientation.w = 1.0;
  autoware_perception_msgs::msg::PredictedObject vehicle;
  vehicle.shape.dimensions.x = 4.79;
  vehicle.shape.dimensions.y = 2.16;
  vehicle.shape.dimensions.z = 1.49;
  auto & pose = vehicle.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = 5.0;
  pose.position.y = 4.10;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI);
  vehicle.kinematics.initial_twist_with_covariance.twist.linear.x = 3.2;
  const auto conflict = [&]() {
    const std::vector<autoware_perception_msgs::msg::PredictedObject> objects{vehicle};
    return !find_rear_collisions(
      ego, objects, make_forward_footprints(objects, params, 0.0), params).empty();
  };
  EXPECT_FALSE(conflict());
  pose.position.y = 3.60;
  EXPECT_TRUE(conflict());
  pose.position.y = 4.10;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI + 0.20);
  EXPECT_TRUE(conflict());
}

TEST(TestObjectFiltering, UnrelatedVehicleDoesNotInheritRearHoldMargin)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_rear_offset = 3.0;
  params.ego_lateral_offset = 2.0;
  params.time_horizon = 5.0;
  EgoData ego;
  ego.pose.orientation.w = 1.0;
  autoware_perception_msgs::msg::PredictedObject crossing;
  crossing.shape.dimensions.x = 4.0;
  crossing.shape.dimensions.y = 2.0;
  crossing.shape.dimensions.z = 1.5;
  auto & pose = crossing.kinematics.initial_pose_with_covariance.pose;
  pose.position.x = -4.5;
  pose.position.y = 6.5;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI_2);
  crossing.kinematics.initial_twist_with_covariance.twist.linear.x = 1.2;
  std::vector<autoware_perception_msgs::msg::PredictedObject> objects{crossing, crossing};
  objects[1].object_id.uuid[0] = 1;
  const std::unordered_set<std::string> active{std::string(32, '0')};
  auto collisions = find_rear_collisions(
    ego, objects, make_forward_footprints(objects, params, 1.0, &active), params);
  ASSERT_EQ(collisions.size(), 1u);
  EXPECT_EQ(collisions.front().object_uuid, *active.begin());
  objects[1].kinematics.initial_pose_with_covariance.pose.position.x = -2.5;
  collisions = find_rear_collisions(
    ego, objects, make_forward_footprints(objects, params, 1.0, &active), params);
  EXPECT_EQ(collisions.size(), 2u);
}

TEST(TestObjectFiltering, PastCrossingMustStillBeReachableByTheFullBus)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_longitudinal_offset = 7.3;
  params.ego_rear_offset = 3.0;
  params.ego_lateral_offset = 2.1;
  params.stop_distance_buffer = 0.5;
  EgoData ego;
  ego.pose.orientation.w = 1.0;
  for (int x = -35; x <= 20; ++x) {
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.pose = ego.pose;
    point.pose.position.x = x;
    ego.trajectory.push_back(point);
  }
  ego.first_trajectory_idx = 35;
  geometry_msgs::msg::Pose crossing;
  crossing.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  const auto intersects = [&](const double x) {
    autoware_utils::Polygon2d area{
      {{x-0.5,-3.}, {x-0.5,3.}, {x+0.5,3.}, {x+0.5,-3.}, {x-0.5,-3.}}, {}};
    return bool(find_closest_collision_point(ego, crossing, area));
  };
  make_ego_footprint_rtree(ego, params);
  EXPECT_FALSE(intersects(-24.0));
  EXPECT_FALSE(intersects(-6.0));  // old footprint inside the broad-phase circle
  EXPECT_TRUE(intersects(-3.8));   // same margin retained behind the rear
  ego.pose.position.x = -3.0;
  make_ego_footprint_rtree(ego, params);
  EXPECT_TRUE(intersects(-6.0));  // measured pose must also be enclosed
  ego.pose.position.x = 0.0;
  make_ego_footprint_rtree(ego, params);
  EXPECT_TRUE(intersects(-2.0));
  EXPECT_TRUE(intersects(12.0));

  auto revisit = ego.trajectory.front();
  ego.trajectory.push_back(revisit);
  make_ego_footprint_rtree(ego, params);
  EXPECT_TRUE(intersects(-24.0));
}

TEST(TestObjectFiltering, CrossingClearsBeforeEgoCanReachItsFootprint)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam params{};
  params.ego_longitudinal_offset = 7.3;
  params.ego_lateral_offset = 2.1;
  params.add_duration_buffer = 0.5;
  EgoData ego;
  ego.pose.orientation.w = 1.0;
  ego.speed = 2.1;
  ego.acceleration_bound = 2.0;
  ego.braking_reserve_m = 10.0;
  for (int x = 0; x <= 75; ++x) {
    autoware_planning_msgs::msg::TrajectoryPoint p;
    p.pose = ego.pose;
    p.pose.position.x = x;
    ego.trajectory.push_back(p);
  }
  make_ego_footprint_rtree(ego, params);
  geometry_msgs::msg::Pose pose;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  SweptObjectFootprint crossing;
  crossing.start_pose = crossing.end_pose = pose;
  crossing.polygon = {{{61,-2},{61,2},{63,2},{63,-2},{61,-2}},{}};
  crossing.clears_by_s = 1.0;
  std::vector<autoware_perception_msgs::msg::PredictedObject> objects(1);
  EXPECT_TRUE(find_collisions(ego, objects, {{crossing}}, params).empty());
  ego.braking_reserve_m = 65.0;
  EXPECT_FALSE(find_collisions(ego, objects, {{crossing}}, params).empty());
  ego.braking_reserve_m = 10.0;
  crossing.clears_by_s.reset();
  EXPECT_FALSE(find_collisions(ego, objects, {{crossing}}, params).empty());
}

TEST(TestObjectFiltering, FreshStationaryVehicleMustClearTheEntireBusCorridor)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  PlannerParam p{};
  p.ego_longitudinal_offset = 7.3;
  p.ego_rear_offset = 3.0;
  p.ego_lateral_offset = 2.1;
  p.stop_distance_buffer = 0.5;
  p.hysteresis = 1.0;
  p.extra_object_width = 1.0;
  p.time_horizon = 5.0;
  EgoData ego;
  ego.pose.orientation.w = 1.0;
  for (int x = 0; x <= 30; ++x) {
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.pose = ego.pose;
    point.pose.position.x = x;
    ego.trajectory.push_back(point);
  }
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.0;
  object.shape.dimensions.y = 2.0;
  auto & k = object.kinematics;
  auto & pose = k.initial_pose_with_covariance.pose;
  pose = ego.pose;
  pose.position.x = -3.0;
  pose.position.y = 6.0;
  k.predicted_paths.resize(1);
  auto & branch = k.predicted_paths.front();
  branch.time_step.sec = 1;
  branch.path.assign(6, pose);
  EXPECT_TRUE(stopped_vehicle_clear_of_corridor(ego, object, p));
  branch.path.back().position.y = 0.0;
  EXPECT_FALSE(stopped_vehicle_clear_of_corridor(ego, object, p));
  pose.position.y = 4.5;
  branch.path.assign(6, pose);
  EXPECT_FALSE(stopped_vehicle_clear_of_corridor(ego, object, p));
  pose.position.x = 27.0;
  pose.position.y = 0.0;
  branch.path.assign(6, pose);
  EXPECT_FALSE(stopped_vehicle_clear_of_corridor(ego, object, p));
  branch.path.resize(2);
  EXPECT_FALSE(stopped_vehicle_clear_of_corridor(ego, object, p));
}

TEST(TestObjectFiltering, ConfirmationNeedsDistinctFreshContiguousObservations)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  ObjectStopDecision decision;
  const auto see = [&](int ms, bool clear) {
    return decision.confirmed_stationary_clearance(
      rclcpp::Time(static_cast<int64_t>(ms)*1000000, RCL_ROS_TIME), clear, 0.5);
  };
  EXPECT_FALSE(see(100, true));
  EXPECT_FALSE(see(100, true));
  EXPECT_FALSE(see(700, true));
  EXPECT_FALSE(see(750, false));
  for (int i = 800; i < 1300; i += 100) EXPECT_FALSE(see(i, true));
  EXPECT_TRUE(see(1300, true));
  EXPECT_FALSE(see(200, true));
}

TEST(TestObjectFiltering, CarlaTurningFollowerMustBeWhollyBehindOnMeasuredApproach)
{
  using namespace autoware::motion_velocity_planner::dynamic_obstacle_stop;
  EgoData ego;
  ego.pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  PlannerParam p{};
  p.ego_longitudinal_offset = 7.31;
  p.ego_rear_offset = 2.97;
  p.ego_lateral_offset = 2.1;
  p.stop_distance_buffer = 0.5;
  autoware_perception_msgs::msg::PredictedObject obj;
  obj.classification.resize(1);
  obj.classification[0].label = autoware_perception_msgs::msg::ObjectClassification::CAR;
  obj.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  obj.shape.dimensions.x = 4.;
  obj.shape.dimensions.y = 2.;
  auto & pose = obj.kinematics.initial_pose_with_covariance.pose;
  pose.orientation.w = 1.;
  pose.position.x = -9.;
  const std::vector<geometry_msgs::msg::Pose> trail{pose};
  EXPECT_TRUE(follows_traversed_lane(ego, obj, p, trail));
  EXPECT_FALSE(follows_traversed_lane(ego, obj, p, {}));
  pose.position.y = 3.5;
  EXPECT_FALSE(follows_traversed_lane(ego, obj, p, trail));
  pose.position.y = 0.;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
  EXPECT_FALSE(follows_traversed_lane(ego, obj, p, trail));
  pose.orientation = trail.front().orientation;
  pose.position.x = -4.;
  EXPECT_FALSE(follows_traversed_lane(ego, obj, p, {pose}));
  pose = trail.front();
  obj.classification[0].label = autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN;
  EXPECT_FALSE(follows_traversed_lane(ego, obj, p, trail));
}
