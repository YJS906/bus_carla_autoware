// Copyright 2026 Selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#include "autoware/path_optimizer/mpt_optimizer.hpp"
#include "autoware/path_optimizer/state_equation_generator.hpp"
#include <gtest/gtest.h>
#include <cmath>

namespace autoware::path_optimizer
{
namespace
{
auto frames(double x, double y, double next_yaw)
{
  std::vector<ReferencePoint> points(2);
  points[0].pose.orientation.w = 1.0;
  points[0].delta_arc_length = std::hypot(x, y);
  points[1].pose.position.x = x;
  points[1].pose.position.y = y;
  points[1].pose.orientation = autoware_utils::create_quaternion_from_yaw(next_yaw);
  return points;
}
auto matrix(const std::vector<ReferencePoint> & points)
{
  StateEquationGenerator generator(5.63, 1.22, std::make_shared<autoware_utils::TimeKeeper>());
  return generator.calcMatrix(points);
}
}
TEST(StateEquationFrames, StraightReferenceRetainsExistingMotion)
{
  const auto m = matrix(frames(1.0, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(m.A(2, 0), 1.0);
  EXPECT_DOUBLE_EQ(m.A(2, 1), 1.0);
  EXPECT_DOUBLE_EQ(m.W(2), 0.0);
  EXPECT_DOUBLE_EQ(m.W(3), 0.0);
}
TEST(StateEquationFrames, RotatingReferenceDoesNotMoveStraightVehicleSideways)
{
  auto p = frames(1.0, 0.3, 0.1);
  p[0].delta_arc_length = 1.0;
  const auto m = matrix(p);
  // Straight motion from the origin ends at (1,0), irrespective of the new reference.
  EXPECT_NEAR(m.W(2), -0.3 * std::cos(0.1), 1e-12);
  EXPECT_NEAR(m.W(3), -0.1, 1e-12);
  EXPECT_NEAR(m.A(2, 0), std::cos(0.1), 1e-12);
}
TEST(StateEquationFrames, InvariantUnderRigidWorldTransform)
{
  auto p = frames(1.0, 0.3, 0.1);
  const auto before = matrix(p);
  constexpr double angle = 1.3;
  for (auto & point : p) {
    const auto x = point.pose.position.x;
    const auto y = point.pose.position.y;
    point.pose.position.x = 100 + x * std::cos(angle) - y * std::sin(angle);
    point.pose.position.y = -50 + x * std::sin(angle) + y * std::cos(angle);
    point.pose.orientation = autoware_utils::create_quaternion_from_yaw(point.getYaw() + angle);
  }
  const auto after = matrix(p);
  EXPECT_TRUE(before.A.isApprox(after.A, 1e-12));
  EXPECT_TRUE(before.B.isApprox(after.B, 1e-12));
  EXPECT_TRUE(before.W.isApprox(after.W, 1e-12));
}
TEST(StateEquationFrames, ShortAnchorIntervalAndHeadingWrapStayContinuous)
{
  auto p = frames(0.1, 0.005, 0.05);
  p[0].delta_arc_length = 0.1;
  const auto m = matrix(p);
  EXPECT_NEAR(m.W(2), -0.005 * std::cos(0.05), 1e-12);
  EXPECT_NEAR(m.W(3), -0.05, 1e-12);
  p[0].pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI - 0.01);
  p[1].pose.orientation = autoware_utils::create_quaternion_from_yaw(-M_PI + 0.01);
  EXPECT_NEAR(matrix(p).W(3), -0.02, 1e-12);
}
}  // namespace autoware::path_optimizer
