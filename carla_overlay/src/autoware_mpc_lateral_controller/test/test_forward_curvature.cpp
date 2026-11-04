#include "autoware/mpc_lateral_controller/mpc_utils.hpp"
#include <gtest/gtest.h>
#include <cmath>
namespace mpc = autoware::motion::control::mpc_lateral_controller;

TEST(ForwardCurvature, ReplannedHistoryDoesNotCommandTurnOnStraightFuture)
{
  mpc::MPCTrajectory trajectory;
  for (int i = 0; i <= 100; ++i) {
    const double x = (i - 30) * 0.1;
    trajectory.push_back(x, x < 0.0 ? 0.1 * x * x : 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, i * 0.05);
  }
  const auto original = mpc::MPCUtils::calcTrajectoryCurvature(15, trajectory);
  const auto corrected = mpc::MPCUtils::calcForwardTrajectoryCurvature(15, trajectory, 30);
  EXPECT_GT(std::abs(original.at(30)), 0.02);
  for (size_t i = 30; i < corrected.size(); ++i) EXPECT_NEAR(corrected.at(i), 0.0, 1e-12);
  for (size_t i = 0; i < 30; ++i) EXPECT_EQ(corrected.at(i), original.at(i));
  EXPECT_EQ(trajectory.size(), 101U);
  EXPECT_DOUBLE_EQ(trajectory.y.at(0), 0.9);
  EXPECT_DOUBLE_EQ(trajectory.vx.at(30), 2.0);
}

TEST(ForwardCurvature, RetainsRealCircularTurn)
{
  mpc::MPCTrajectory trajectory;
  constexpr double radius = 20.0;
  for (int i = 0; i <= 100; ++i) {
    const double angle = (i - 30) * 0.1 / radius;
    trajectory.push_back(radius * std::sin(angle), radius * (1.0 - std::cos(angle)),
      0.0, angle, 2.0, 0.0, 0.0, i * 0.05);
  }
  const auto corrected = mpc::MPCUtils::calcForwardTrajectoryCurvature(15, trajectory, 30);
  for (size_t i = 30; i < corrected.size(); ++i) EXPECT_NEAR(corrected.at(i), 1.0 / radius, 1e-9);
}

TEST(ForwardCurvature, InsufficientFutureRetainsExistingEstimateAndStopHistory)
{
  mpc::MPCTrajectory trajectory;
  for (int i = 0; i < 8; ++i) {
    trajectory.push_back(i, 0.1 * i * i, 0.0, 0.0, i < 4 ? 0.0 : 1.0, 0.0, 0.0, i);
  }
  const auto original = mpc::MPCUtils::calcTrajectoryCurvature(2, trajectory);
  EXPECT_EQ(mpc::MPCUtils::calcForwardTrajectoryCurvature(2, trajectory, 6), original);
  EXPECT_EQ(mpc::MPCUtils::calcForwardTrajectoryCurvature(2, trajectory, 8), original);
  EXPECT_DOUBLE_EQ(trajectory.vx.at(0), 0.0);
  EXPECT_DOUBLE_EQ(trajectory.vx.at(7), 1.0);
}
