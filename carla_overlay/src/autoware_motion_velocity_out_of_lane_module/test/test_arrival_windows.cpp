// Copyright 2026 selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#include "../src/out_of_lane_collisions.hpp"
#include <gtest/gtest.h>

namespace autoware::motion_velocity_planner::out_of_lane
{
namespace
{
void add(OutOfLanePoint & point, double time, unsigned char object, size_t path = 0, size_t index = 0)
{
  CollisionTime value;
  value.collision_time = time;
  value.object_uuid.uuid[0] = object;
  value.object_path_id = path;
  value.sample_index = index;
  point.collision_times.insert(value);
}
OutOfLanePoint evaluate(OutOfLanePoint point, bool previous = false)
{
  point.trajectory_index = 0;
  OutOfLaneData data;
  data.outside_points.push_back(point);
  std::vector<autoware_planning_msgs::msg::TrajectoryPoint> trajectory(1);
  trajectory[0].time_from_start.sec = 5;
  PlannerParam params{};
  params.mode = "ttc";
  params.ttc_threshold = 1.0;
  params.ttc_release_threshold = 3.0;
  ObjectId previous_object{};
  previous_object[0] = 1;
  std::set<ObjectId> active_objects;
  if (previous) active_objects.insert(previous_object);
  calculate_collisions_to_avoid(data, trajectory, params, active_objects);
  return data.outside_points.front();
}
}
TEST(ArrivalWindows, DifferentVehiclesDoNotFillAnUnoccupiedTimeGap)
{
  OutOfLanePoint point{};
  add(point, 0, 1); add(point, 1, 1);
  add(point, 10, 2); add(point, 11, 2);
  const auto result = evaluate(point, true);
  ASSERT_TRUE(result.ttc);
  EXPECT_DOUBLE_EQ(*result.ttc, 4.0);
  EXPECT_FALSE(result.to_avoid);
}
TEST(ArrivalWindows, AlternativePathsRemainSeparate)
{
  OutOfLanePoint point{};
  add(point, 0, 1, 0); add(point, 1, 1, 0);
  add(point, 10, 1, 1); add(point, 11, 1, 1);
  EXPECT_FALSE(evaluate(point).to_avoid);
}
TEST(ArrivalWindows, SamePathIntervalAndNearArrivalStillRequireYield)
{
  OutOfLanePoint point{};
  add(point, 4, 1, 0, 0); add(point, 6, 1, 0, 1);
  EXPECT_TRUE(evaluate(point).to_avoid);
  point.collision_times.clear();
  add(point, 5.5, 2);
  EXPECT_TRUE(evaluate(point).to_avoid);
}
TEST(ArrivalWindows, ReturnAfterClearSamplesDoesNotFillVacantInterval)
{
  OutOfLanePoint point{};
  add(point, 0, 1, 0, 0);
  add(point, 10, 1, 0, 10);
  EXPECT_FALSE(evaluate(point, true).to_avoid);
  add(point, 5, 2);
  const auto result = evaluate(point);
  EXPECT_TRUE(result.to_avoid);
  ASSERT_EQ(result.blocking_objects.size(), 1u);
  EXPECT_EQ(result.blocking_objects.begin()->first[0], 2);
}
TEST(ArrivalWindows, ReleaseThresholdOnlyHoldsThePreviouslyConflictingVehicle)
{
  OutOfLanePoint point{};
  add(point, 7.9, 1);
  add(point, 7.9, 2);
  const auto result = evaluate(point, true);
  EXPECT_TRUE(result.to_avoid);
  ASSERT_EQ(result.blocking_objects.size(), 1u);
  EXPECT_EQ(result.blocking_objects.begin()->first[0], 1);
  point.collision_times.clear();
  add(point, 7.9, 2);
  EXPECT_FALSE(evaluate(point, true).to_avoid);
  add(point, 5.1, 2);
  EXPECT_TRUE(evaluate(point, true).to_avoid);
}
TEST(ArrivalWindows, EqualTimeDoesNotDiscardAnotherVehicleOrBranch)
{
  OutOfLanePoint point{};
  add(point, 0, 1); add(point, 0, 2); add(point, 0, 2, 1);
  EXPECT_EQ(point.collision_times.size(), 3u);
}
TEST(ArrivalWindows, ClearedEvidenceDoesNotKeepOldArrivalTime)
{
  OutOfLanePoint point{};
  point.ttc = 0.0; point.min_object_arrival_time = 0.0;
  point.max_object_arrival_time = 1.0;
  const auto result = evaluate(point);
  EXPECT_FALSE(result.ttc);
  EXPECT_FALSE(result.min_object_arrival_time);
  EXPECT_FALSE(result.to_avoid);
}
}  // namespace autoware::motion_velocity_planner::out_of_lane
