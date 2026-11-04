// Copyright 2026 selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#include "autoware/path_optimizer/utils/trajectory_utils.hpp"

#include <tf2/utils.hpp>
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using autoware::path_optimizer::TrajectoryPoint;
namespace utils = autoware::path_optimizer::trajectory_utils;

namespace
{
TrajectoryPoint point(double x, double y, double yaw, float velocity)
{
  TrajectoryPoint p;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  p.longitudinal_velocity_mps = velocity;
  return p;
}
}

TEST(OptimizedResampling, PreservesHeadingStatesAndExistingPositionVelocityStopSamples)
{
  const std::vector<TrajectoryPoint> input{
    point(0.0, 0.0, 0.0, 2.0), point(1.0, -0.2, -0.4, 2.0),
    point(1.8, -0.8, -0.8, 0.0), point(2.3, -1.7, -1.2, 0.0)};
  const auto old = utils::resampleTrajectoryPoints(input, 0.2);
  const auto output = utils::resampleOptimizedTrajectoryPoints(input, 0.2);
  ASSERT_EQ(old.size(), output.size());
  EXPECT_NEAR(tf2::getYaw(output.front().pose.orientation), 0.0, 1e-6);
  EXPECT_NEAR(tf2::getYaw(output.back().pose.orientation), -1.2, 1e-6);
  EXPECT_GT(std::abs(tf2::getYaw(old.front().pose.orientation)), 0.01);
  bool have_stop = false;
  for (size_t i = 0; i < output.size(); ++i) {
    EXPECT_EQ(output[i].pose.position, old[i].pose.position);
    EXPECT_FLOAT_EQ(output[i].longitudinal_velocity_mps, old[i].longitudinal_velocity_mps);
    const auto yaw = tf2::getYaw(output[i].pose.orientation);
    EXPECT_TRUE(std::isfinite(yaw));
    EXPECT_LE(yaw, 1e-6);
    EXPECT_GE(yaw, -1.2 - 1e-6);
    if (output[i].longitudinal_velocity_mps == 0.0) have_stop = true;
  }
  EXPECT_TRUE(have_stop);
}

TEST(OptimizedResampling, HeadingInterpolationTakesShortArcAcrossPi)
{
  const std::vector<TrajectoryPoint> input{
    point(0.0, 0.0, 3.10, 1.0), point(-1.0, 0.0, -3.10, 1.0),
    point(-2.0, -0.1, -3.0, 0.0)};
  const auto output = utils::resampleOptimizedTrajectoryPoints(input, 0.25);
  ASSERT_GE(output.size(), 5U);
  for (size_t i = 0; i <= 4; ++i) {
    EXPECT_GT(std::abs(tf2::getYaw(output[i].pose.orientation)), 3.09);
  }
}
