// SPDX-License-Identifier: Apache-2.0
#include <selfcar/trajectory_safety/reachable_pose_envelope.hpp>
#include <gtest/gtest.h>

TEST(RosaSweep, PreservesWheelMirrorAndTrackingError)
{
  using namespace selfcar::trajectory_safety;
  autoware::vehicle_info_utils::VehicleInfo v{};
  v.wheel_base_m = 5.6301014;
  v.wheel_tread_m = 2.61667973;
  v.front_overhang_m = 1.67606342;
  v.rear_overhang_m = 2.96652022;
  v.left_overhang_m = .78461315;
  v.right_overhang_m = .63895551;
  v.vehicle_height_m = 4.25284815;
  v.vehicle_width_m = 4.04024839;
  v.max_longitudinal_offset_m = v.wheel_base_m + v.front_overhang_m;
  std::vector<autoware_planning_msgs::msg::TrajectoryPoint> path(4);
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].pose.orientation.w = 1.;
    path[i].pose.position.x = i;
    path[i].longitudinal_velocity_mps = 1.;
  }
  auto pose = path.front().pose;
  const auto sweep = [&](bool enable) {
    return createReachablePosePolygons(
      path, v, pose, .4, true, 1., 1., EgoMotion{1., 1.}, 0., enable);
  };
  const auto covers = [](const auto & polygon, double x, double y) {
    return boost::geometry::covered_by(autoware_utils_geometry::Point2d(x, y), polygon);
  };
  const auto result = sweep(true);
  ASSERT_EQ(result.size(), path.size());
  EXPECT_TRUE(covers(result.front(), 5.63, -2.34));
  EXPECT_TRUE(covers(result.front(), 6.5, 2.49));
  EXPECT_FALSE(covers(result.front(), -2., 2.38));
  EXPECT_TRUE(covers(result[1], -2.9, -2.20));
  pose.position.y = .3;
  EXPECT_TRUE(covers(sweep(true)[1], 6.5, 2.79));
  v.wheel_base_m = 3.;
  EXPECT_TRUE(boost::geometry::equals(sweep(true)[0], sweep(false)[0]));
}

TEST(RosaSweep, PreservesPhysicalSidesWithoutFillingCabinWedge)
{
  using namespace selfcar::trajectory_safety;
  autoware::vehicle_info_utils::VehicleInfo v{};
  v.wheel_base_m = 5.6301014;
  v.wheel_tread_m = 2.61667973;
  v.front_overhang_m = 1.67606342;
  v.rear_overhang_m = 2.96652022;
  v.left_overhang_m = .78461315;
  v.right_overhang_m = .63895551;
  v.vehicle_height_m = 4.25284815;
  v.vehicle_width_m = 4.04024839;
  v.max_longitudinal_offset_m = v.wheel_base_m + v.front_overhang_m;
  std::vector<autoware_planning_msgs::msg::TrajectoryPoint> path(4);
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].pose.orientation.w = 1.;
    path[i].pose.position.x = i;
    path[i].longitudinal_velocity_mps = 1.;
  }
  auto pose = path.front().pose;
  const auto sweep = [&](bool enable) {
    return createReachablePosePolygons(
      path, v, pose, .4, true, 1., 1., EgoMotion{1., 1.}, 0., enable);
  };
  const auto covers = [](const auto & polygon, double x, double y) {
    return boost::geometry::covered_by(autoware_utils_geometry::Point2d(x, y), polygon);
  };
  const auto part = [&](SweepSection section) {
    return createReachablePosePolygons(
      path, v, pose, .4, true, 1., 1., EgoMotion{1., 1.}, 0., true, section);
  };
  const auto cabin = part(SweepSection::Cabin);
  const auto front = part(SweepSection::Front);
  EXPECT_TRUE(covers(sweep(true)[0], 2., -2.27));
  EXPECT_FALSE(covers(cabin[0], 2., -2.27));
  EXPECT_FALSE(covers(front[0], 2., -2.27));
  EXPECT_TRUE(covers(cabin[0], 2., -2.20));
  EXPECT_TRUE(covers(cabin[0], 4.8, -2.20));
  EXPECT_TRUE(covers(front[0], 4.8, -2.20));
  EXPECT_TRUE(covers(front[0], 5.63, -2.34));
  EXPECT_TRUE(covers(front[0], 6.5, 2.49));
  EXPECT_TRUE(covers(cabin[1], -2.9, -2.20));
  pose.position.y = .3;
  EXPECT_TRUE(covers(part(SweepSection::Front)[1], 6.5, 2.79));
}
