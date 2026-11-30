// Copyright 2026 selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#include "autoware/map_based_prediction/path_generator/decaying_motion.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

using autoware::map_based_prediction::decayingMotionDistance;

TEST(DecayingMotion, StartsAtMeasuredVelocity)
{
  EXPECT_DOUBLE_EQ(decayingMotionDistance(2., 1., 0., 2.5, 20.), 0.);
  EXPECT_NEAR(decayingMotionDistance(2., 1., 1e-4, 2.5, 20.) / 1e-4, 2., 1e-4);
  EXPECT_DOUBLE_EQ(decayingMotionDistance(2., 0., 3., 2.5, 20.), 6.);
  EXPECT_DOUBLE_EQ(decayingMotionDistance(-2., 0., 3., 2.5, 20.), -6.);
}

TEST(DecayingMotion, AgreesWithNumericalIntegrationAndStopsWithoutReversing)
{
  const double step=.0001;
  for (const double acceleration : {-3., -0.1, 0., 1., 4.}) {
    double velocity=2., distance=0.;
    for (int i=0; i<30000; ++i) {
      const double next=std::clamp(velocity + acceleration * std::exp(-std::log(2.) / 2.5 * i * step) * step,0.,8.);
      distance += (velocity+next)*.5*step;
      velocity=next;
    }
    EXPECT_NEAR(decayingMotionDistance(2.,acceleration,3.,2.5,8.),distance,.001);
  }
  EXPECT_DOUBLE_EQ(decayingMotionDistance(0.,-2.,3.,2.5,8.),0.);
  EXPECT_NEAR(decayingMotionDistance(2.,-3.,3.,2.5,8.),
              decayingMotionDistance(2.,-3.,30.,2.5,8.),1e-12);
}

TEST(DecayingMotion, DoesNotInstantlyReduceAnAlreadySpeedingVehicle)
{
  EXPECT_GT(decayingMotionDistance(10.,1.,3.,2.5,8.),30.);
  EXPECT_THROW(decayingMotionDistance(2.,1.,3.,0.,8.),std::invalid_argument);
}
