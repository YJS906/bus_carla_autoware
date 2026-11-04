// Copyright 2026
// Licensed under the Apache License, Version 2.0.
#include "collision_height.hpp"
#include <boost/geometry.hpp>
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

namespace autoware::motion_velocity_planner::obstacle_stop_height
{
class CollisionHeight : public ::testing::Test {
protected:
  Odometry ego;
  VehicleInfo info;
  std::vector<TrajectoryPoint> path;
  autoware_perception_msgs::msg::PredictedObject object;
  void SetUp() override {
    info.min_longitudinal_offset_m = -2.9665202;
    info.max_longitudinal_offset_m = 7.306164827;
    info.min_lateral_offset_m = -1.947295376;
    info.max_lateral_offset_m = 2.092953019;
    info.min_height_offset_m = 0.0;
    info.max_height_offset_m = 4.2528481483;
    ego.pose.pose.orientation.w = 1.0;
    ego.pose.pose.position.z = 10.0;
    path.resize(2);
    for (auto & p : path) p.pose = ego.pose.pose;
    path.back().pose.position.x = 100.0;
    object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    object.shape.dimensions.x = 4.8;
    object.shape.dimensions.y = 2.0;
    object.shape.dimensions.z = 1.55;
    object.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;
    object.kinematics.initial_pose_with_covariance.pose.position.z = 0.775;
  }
  bool possible() {
    return collision_height_possible(path, ego, info, object,
      object.kinematics.initial_pose_with_covariance.pose, 5.0);
  }
};
TEST_F(CollisionHeight, SeparateRoadLevel) { EXPECT_FALSE(possible()); }
TEST_F(CollisionHeight, SameLevelRetainsCollision) {
  object.kinematics.initial_pose_with_covariance.pose.position.z = 10.775;
  EXPECT_TRUE(possible());
}
TEST_F(CollisionHeight, FutureEgoRampRetainsCollision) {
  path.back().pose.position.z = 0.0;
  EXPECT_TRUE(possible());
}
TEST_F(CollisionHeight, AnyFutureObjectRampRetainsCollision) {
  autoware_perception_msgs::msg::PredictedPath prediction;
  auto pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.z = 10.0;
  prediction.path.push_back(pose);
  prediction.confidence = 0.001;
  object.kinematics.predicted_paths.push_back(prediction);
  EXPECT_TRUE(possible());
}
TEST_F(CollisionHeight, VerticalMotionRetainsCollision) {
  object.kinematics.initial_twist_with_covariance.twist.linear.z = 2.0;
  EXPECT_TRUE(possible());
}
TEST_F(CollisionHeight, UnknownHeightAndVarianceRetainCollision) {
  object.shape.dimensions.z = 0.0;
  EXPECT_TRUE(possible());
  object.shape.dimensions.z = 1.55;
  ego.pose.covariance[14] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(possible());
}
TEST_F(CollisionHeight, TouchingIsNotExcluded) {
  EXPECT_TRUE(height_ranges_overlap(HeightRange{1.0, 2.0}, HeightRange{2.0, 3.0}));
}
TEST_F(CollisionHeight, RollPitchBodyEnclosed) {
  const double pitch = 0.6;
  for (auto & p : path) {
    p.pose.orientation.y = std::sin(pitch / 2.0);
    p.pose.orientation.w = std::cos(pitch / 2.0);
  }
  const auto range = trajectory_height_range(path, ego, info);
  ASSERT_TRUE(range);
  for (const double x : {info.min_longitudinal_offset_m, info.max_longitudinal_offset_m}) {
    for (const double z : {info.min_height_offset_m, info.max_height_offset_m}) {
      const double height = 10.0 - std::sin(pitch) * x + std::cos(pitch) * z;
      EXPECT_LE(range->first, height);
      EXPECT_GE(range->second, height);
    }
  }
}
TEST_F(CollisionHeight, DistantRampDoesNotContaminateBridgeStep) {
  path.resize(4, path.front());
  for (size_t i = 0; i < path.size(); ++i) path[i].pose.position.x = 50.0 * i;
  path.back().pose.position.z = 0.0;
  const auto steps = trajectory_step_height_ranges(path, ego, info);
  const auto obstacle = object_height_range(object, 5.0);
  EXPECT_FALSE(height_ranges_overlap(steps[0], obstacle));
  EXPECT_FALSE(height_ranges_overlap(steps[1], obstacle));
  EXPECT_FALSE(height_ranges_overlap(steps[2], obstacle));
  EXPECT_TRUE(height_ranges_overlap(steps[3], obstacle));
  // The former global check intentionally still sees the distant ramp.
  EXPECT_TRUE(possible());
}
TEST_F(CollisionHeight, SameLevelAndLowConfidenceRampKeepEveryStep) {
  autoware_perception_msgs::msg::PredictedPath prediction;
  auto pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.z = 10.775;
  prediction.path.push_back(pose);
  prediction.confidence = 0.001;
  object.kinematics.predicted_paths.push_back(prediction);
  const auto steps = trajectory_step_height_ranges(path, ego, info);
  for (const auto & step : steps) EXPECT_TRUE(height_ranges_overlap(step, object_height_range(object, 5.0)));
}
TEST_F(CollisionHeight, LocalUnknownKeepsCheckAndCurrentBodyIsIncluded) {
  path.back().pose.orientation.w = 0.0;
  auto steps = trajectory_step_height_ranges(path, ego, info);
  EXPECT_FALSE(steps.back());
  path.back().pose.orientation.w = 1.0;
  ego.pose.pose.position.z = 0.0;
  steps = trajectory_step_height_ranges(path, ego, info);
  for (const auto & step : steps) EXPECT_TRUE(height_ranges_overlap(step, object_height_range(object, 5.0)));
}
TEST_F(CollisionHeight, IntermediateRotatedFullBodyIsEnclosed) {
  const double pitch_a = -0.8, pitch_b = 0.9;
  path[0].pose.orientation.y = std::sin(pitch_a / 2.0);
  path[0].pose.orientation.w = std::cos(pitch_a / 2.0);
  path[1].pose.orientation.y = std::sin(pitch_b / 2.0);
  path[1].pose.orientation.w = std::cos(pitch_b / 2.0);
  path[1].pose.position.z = 5.0;
  const auto steps = trajectory_step_height_ranges(path, ego, info);
  ASSERT_TRUE(steps[1]);
  for (int i = 0; i <= 100; ++i) {
    const double t = i / 100.0, pitch = pitch_a + t * (pitch_b - pitch_a);
    for (const double x : {info.min_longitudinal_offset_m, info.max_longitudinal_offset_m}) {
      for (const double z : {info.min_height_offset_m, info.max_height_offset_m}) {
        const double height = 10.0 - 5.0*t - std::sin(pitch)*x + std::cos(pitch)*z;
        EXPECT_LE(steps[1]->first, height);
        EXPECT_GE(steps[1]->second, height);
      }
    }
  }
}
TEST_F(CollisionHeight, PolygonMaskPreservesIndexAndRampCollision) {
  path.resize(3, path.front());
  path[1].pose.position.x = 50.0;
  path[2].pose.position.x = 100.0;
  path[2].pose.position.z = 0.0;
  autoware_utils_geometry::Polygon2d polygon;
  boost::geometry::read_wkt("POLYGON((0 0,0 1,1 1,1 0,0 0))", polygon);
  std::vector<autoware_utils_geometry::Polygon2d> polygons(3, polygon);
  filter_height_disjoint_steps(polygons, path, ego, info, object,
    object.kinematics.initial_pose_with_covariance.pose, 5.0);
  ASSERT_EQ(polygons.size(), 3U);
  EXPECT_TRUE(boost::geometry::is_empty(polygons[0]));
  EXPECT_TRUE(boost::geometry::disjoint(polygons[0], polygon));
  EXPECT_TRUE(boost::geometry::is_empty(polygons[1]));
  EXPECT_TRUE(boost::geometry::equals(polygons[2], polygon));
}
TEST_F(CollisionHeight, SameMeasuredAttitudeAndVerticalUncertaintyAsExistingCheck) {
  ego.pose.covariance[14] = 0.01;
  ego.pose.covariance[21] = ego.pose.covariance[28] = ego.pose.covariance[35] = 1.0;
  const auto whole = trajectory_height_range(path, ego, info);
  const auto steps = trajectory_step_height_ranges(path, ego, info);
  ASSERT_TRUE(whole);
  for (const auto & step : steps) {
    ASSERT_TRUE(step);
    EXPECT_DOUBLE_EQ(step->first, whole->first);
    EXPECT_DOUBLE_EQ(step->second, whole->second);
  }
}
}  // namespace autoware::motion_velocity_planner::obstacle_stop_height
