// Copyright 2026 Selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#include "autoware/behavior_path_lane_change_module/utils/goal_stopping_corridor.hpp"
#include "autoware/behavior_path_lane_change_module/utils/stationary_preparation.hpp"
#include <autoware/behavior_path_planner_common/utils/path_safety_checker/trajectory_collision.hpp>
#include <gtest/gtest.h>

namespace autoware::behavior_path_planner::utils::lane_change
{
namespace
{
auto straight(double start, double end, double y = 0.0)
{
  autoware_internal_planning_msgs::msg::PathWithLaneId result;
  for (double x = start; x <= end; x += 1.0) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId p;
    p.point.pose.position.x = x;
    p.point.pose.position.y = y;
    p.point.pose.orientation.w = 1.0;
    result.points.push_back(p);
  }
  return result;
}
}
TEST(GoalStoppingCorridor, PreservesStopMarginWithoutMovingServiceGoal)
{
  const auto path = straight(0, 20);
  const auto result = goal_stopping_corridor(path, straight(20, 24), 16, 2, 22.5);
  ASSERT_TRUE(result);
  EXPECT_GE(motion_utils::calcArcLength(result->points), 22.5);
  EXPECT_EQ(path.points.back().point.pose.position.x, 20);
}
TEST(GoalStoppingCorridor, BrakingMustFinishBeforeGoal)
{
  EXPECT_FALSE(goal_stopping_corridor(straight(0, 20), straight(20, 40), 18, 3, 25.5));
}
TEST(GoalStoppingCorridor, RoadMustContinueThroughWholeMargin)
{
  EXPECT_FALSE(goal_stopping_corridor(straight(0, 20), straight(20, 22), 16, 2, 22.5));
}
TEST(GoalStoppingCorridor, ObstacleBeyondGoalStillRejectsStoppingCorridor)
{
  const auto path = straight(0, 20);
  const auto result = goal_stopping_corridor(path, straight(20, 24), 16, 2, 22.5);
  ASSERT_TRUE(result);
  auto vehicle = autoware::vehicle_info_utils::createVehicleInfo(
    0.3, 0.2, 2.0, 1.6, 1.0, 1.0, 0.2, 0.2, 1.5, 0.6);
  autoware_perception_msgs::msg::PredictedObjects objects;
  autoware_perception_msgs::msg::PredictedObject object;
  object.kinematics.initial_pose_with_covariance.pose.position.x = 25.0;
  object.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;
  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 1.0;
  object.shape.dimensions.y = 1.0;
  object.shape.dimensions.z = 1.0;
  objects.objects.push_back(object);
  const auto collision = path_safety_checker::checkStaticTrajectory(
    *result, objects, vehicle, path.points.front().point.pose, 0.0, 22.5,
    path_safety_checker::TrajectoryCollisionParameters{});
  EXPECT_TRUE(collision.valid);
  EXPECT_FALSE(collision.is_safe());
}
TEST(GoalStoppingCorridor, RejectsDisconnectedOrReversedContinuation)
{
  EXPECT_FALSE(goal_stopping_corridor(straight(0, 20), straight(20, 24, 0.1), 16, 2, 22.5));
  auto reverse = straight(20, 24);
  reverse.points.front().point.pose.orientation.w = 0.0;
  reverse.points.front().point.pose.orientation.z = 1.0;
  EXPECT_FALSE(goal_stopping_corridor(straight(0, 20), reverse, 16, 2, 22.5));
}
TEST(StationaryPreparation, PreservesActualPositionAndHeading)
{
  const auto original = straight(0, 20);
  auto ego = original.points[5].point.pose;
  ego.position.y = -0.75;
  ego.orientation = autoware_utils::create_quaternion_from_yaw(0.005);
  const auto result = stationary_preparation_reference(original, ego, 5.0);
  ASSERT_TRUE(result);
  EXPECT_NEAR(result->points[5].point.pose.position.x, ego.position.x, 1e-9);
  EXPECT_NEAR(result->points[5].point.pose.position.y, ego.position.y, 1e-9);
  EXPECT_NEAR(tf2::getYaw(result->points[5].point.pose.orientation), 0.005, 1e-9);
  EXPECT_EQ(original.points[5].point.pose.position.y, 0.0);
}
TEST(StationaryPreparation, RejectsCurvesLargeOffsetsAndOppositeHeading)
{
  auto path = straight(0, 20);
  auto ego = path.points[5].point.pose;
  ego.position.y = 1.1;
  EXPECT_FALSE(stationary_preparation_reference(path, ego, 5.0));
  ego.position.y = 0.0;
  ego.orientation = autoware_utils::create_quaternion_from_yaw(0.1);
  EXPECT_FALSE(stationary_preparation_reference(path, ego, 5.0));
  ego.orientation.w = 1.0; ego.orientation.z = 0.0;
  for (size_t i = 8; i < path.points.size(); ++i) {
    path.points[i].point.pose.position.y = 0.1 * (i - 7);
    path.points[i].point.pose.orientation = autoware_utils::create_quaternion_from_yaw(0.1);
  }
  EXPECT_FALSE(stationary_preparation_reference(path, ego, 5.0));
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
