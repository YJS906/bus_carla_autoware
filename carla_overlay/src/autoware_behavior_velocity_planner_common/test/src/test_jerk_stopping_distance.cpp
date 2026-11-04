// Copyright 2026
// Licensed under the Apache License, Version 2.0.
#include "autoware/behavior_velocity_planner_common/utilization/util.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

namespace
{
double integrateStop(double v, double a, const double limit, const double jerk)
{
  constexpr double dt = 0.0001;
  double distance = 0.0;
  for (unsigned i = 0; v > 0.0 && i < 1000000; ++i) {
    const double midpoint_acceleration = std::max(limit, a + jerk * dt / 2.0);
    const double next_velocity = std::max(0.0, v + midpoint_acceleration * dt);
    distance += (v + next_velocity) * dt / 2.0;
    v = next_velocity;
    a = std::max(limit, a + jerk * dt);
  }
  EXPECT_EQ(v, 0.0);
  return distance;
}
}  // namespace

using autoware::behavior_velocity_planner::planning_utils::calcJudgeLineDistWithJerkLimit;

TEST(JerkStoppingDistance, StopsBeforeReachingTargetDeceleration)
{
  // 1.5 m/s, zero acceleration, -2 m/s^3: t=sqrt(1.5), d=1.5*t-t^3/3.
  EXPECT_NEAR(calcJudgeLineDistWithJerkLimit(1.5, 0.0, -2.8, -2.0, 0.0),
              std::sqrt(1.5), 1e-12);
  EXPECT_NEAR(calcJudgeLineDistWithJerkLimit(0.1, 0.0, -2.8, -5.0, 0.0),
              0.0133333333333333, 1e-12);
}

TEST(JerkStoppingDistance, AgreesWithNumericallyIntegratedMotion)
{
  for (const double velocity : {0.01, 0.1, 0.5, 1.5, 3.0, 5.0, 10.0}) {
    for (const double acceleration : {-2.8, -1.5, -0.5, 0.0, 0.5, 1.0}) {
      for (const double limit : {-2.8, -3.0}) {
        for (const double jerk : {-2.0, -5.0}) {
          SCOPED_TRACE(::testing::Message() << velocity << ", " << acceleration << ", "
                                           << limit << ", " << jerk);
          EXPECT_NEAR(calcJudgeLineDistWithJerkLimit(velocity, acceleration, limit, jerk, 0.0),
                      integrateStop(velocity, acceleration, limit, jerk), 1e-5);
        }
      }
    }
  }
}

TEST(JerkStoppingDistance, PreservesReactionTravelAndStationaryBehavior)
{
  EXPECT_EQ(calcJudgeLineDistWithJerkLimit(0.0, 0.0, -2.8, -2.0, 0.4), 0.0);
  for (const double delay : {0.1, 0.4, 1.0}) {
    EXPECT_NEAR(calcJudgeLineDistWithJerkLimit(1.5, 0.0, -2.8, -2.0, delay),
                std::sqrt(1.5) + 1.5 * delay, 1e-12);
  }
}
