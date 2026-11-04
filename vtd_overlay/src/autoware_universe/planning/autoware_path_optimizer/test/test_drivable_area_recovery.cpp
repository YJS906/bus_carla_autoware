// Copyright 2026 selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#include "autoware/path_optimizer/utils/drivable_area_recovery.hpp"
#include "autoware/path_optimizer/utils/road_clearance.hpp"

#include <gtest/gtest.h>

using autoware::path_optimizer::DrivableAreaRecoveryState;

TEST(BoundarySettledStop, BrakingCreepAndYawDoNotConsumeARecovery)
{
  autoware::path_optimizer::SettledStopState state;
  EXPECT_FALSE(state.update(100.0, 0.05, -0.014));
  EXPECT_FALSE(state.update(100.2, 0.0, 0.0));
  EXPECT_FALSE(state.update(100.4, 0.45, -0.045));
  EXPECT_FALSE(state.update(100.8, 0.0, 0.0));
  EXPECT_FALSE(state.update(101.0, 0.0, 0.02));
  EXPECT_FALSE(state.update(101.2, 0.0, 0.0));
  EXPECT_FALSE(state.update(101.8, 0.0, 0.0));
  EXPECT_TRUE(state.update(102.2, 0.0, 0.0));
  EXPECT_FALSE(state.update(102.3, 0.02, 0.0));
  EXPECT_FALSE(state.update(102.4, 0.0, 0.0));
}

TEST(BoundarySettledStop, ClockJumpRequiresNewEvidence)
{
  autoware::path_optimizer::SettledStopState state;
  EXPECT_FALSE(state.update(100.0, 0.0, 0.0));
  EXPECT_TRUE(state.update(101.0, 0.0, 0.0));
  EXPECT_FALSE(state.update(10.0, 0.0, 0.0));
  EXPECT_FALSE(state.update(12.0, 0.0, 0.0));
  EXPECT_TRUE(state.update(13.0, 0.0, 0.0));
}

TEST(RoadClearance, StraightBendTransitionAndUnchangedDefault)
{
  using autoware::path_optimizer::roadClearance;
  EXPECT_DOUBLE_EQ(roadClearance(0.0, 0.1, 0.3), 0.1);
  EXPECT_NEAR(roadClearance(0.0045, 0.1, 0.3), 0.2, 1e-12);
  EXPECT_DOUBLE_EQ(roadClearance(-0.01, 0.1, 0.3), 0.3);
  EXPECT_DOUBLE_EQ(roadClearance(0.1, 0.3, 0.3), 0.3);
  EXPECT_DOUBLE_EQ(roadClearance(0.0, 0.3, 0.3), 0.3);
}

TEST(BoundaryColdRetry, OncePerEpisodeEvenAfterTenSeconds)
{
  DrivableAreaRecoveryState state;
  EXPECT_TRUE(state.update(100.0, true, true));
  for (int i = 1; i <= 200; ++i) EXPECT_FALSE(state.update(100.0 + i * 0.1, true, true));
}
TEST(BoundaryColdRetry, MovingDoesNotConsumeTheStoppedRetry)
{
  DrivableAreaRecoveryState state;
  EXPECT_FALSE(state.update(100.0, true, false));
  EXPECT_TRUE(state.update(100.1, true, true));
  EXPECT_FALSE(state.update(100.2, false, true));
  EXPECT_FALSE(state.update(100.3, true, true));  // A single clear frame is not a new episode.
  for (int i = 0; i <= 12; ++i) EXPECT_FALSE(state.update(100.4 + i * 0.1, false, true));
  EXPECT_TRUE(state.update(101.7, true, true));
}
TEST(BoundaryColdRetry, ClockResetAndRestartDoNotRetainOldEpisode)
{
  DrivableAreaRecoveryState state;
  EXPECT_TRUE(state.update(100.0, true, true));
  EXPECT_TRUE(state.update(10.0, true, true));
  EXPECT_FALSE(state.update(10.1, true, true));
  EXPECT_TRUE(state.update(12.0, true, true));
}

TEST(BoundaryClearanceConfirmation, OrdinaryDrivingAndMovingViolationsDoNotAddHolds)
{
  autoware::path_optimizer::BoundaryClearanceConfirmation state;
  EXPECT_FALSE(state.update(0.0, false, false));
  EXPECT_FALSE(state.update(0.1, true, false));
  EXPECT_FALSE(state.update(0.2, false, false));
}

TEST(BoundaryClearanceConfirmation, IntermittentClearPredictionDoesNotRestartAStoppedBus)
{
  autoware::path_optimizer::BoundaryClearanceConfirmation state;
  EXPECT_FALSE(state.update(348.0, true, true)); // original guard owns the active stop
  EXPECT_TRUE(state.update(349.0, false, false));
  for (int i = 1; i <= 29; ++i) EXPECT_TRUE(state.update(349.0 + i * 0.1, false, false));
  EXPECT_FALSE(state.update(352.0, true, true)); // risk returns before clearance confirmed
  EXPECT_TRUE(state.update(353.0, false, false));
  for (int i = 1; i <= 29; ++i) EXPECT_TRUE(state.update(353.0 + i * 0.1, false, false));
  EXPECT_FALSE(state.update(356.0, false, false));
  EXPECT_FALSE(state.update(356.1, false, false));
}

TEST(BoundaryClearanceConfirmation, ColdOptimizationSuccessStillNeedsClearanceConfirmation)
{
  autoware::path_optimizer::BoundaryClearanceConfirmation state;
  EXPECT_TRUE(state.update(10.0, false, true)); // stationary violation before cold retry
  EXPECT_TRUE(state.update(10.5, false, false));
  state.reset();
  EXPECT_FALSE(state.update(10.6, false, false));
}

TEST(BoundaryClearanceConfirmation, ClockJumpAndMissingEvidenceRestartConfirmation)
{
  autoware::path_optimizer::BoundaryClearanceConfirmation state;
  EXPECT_FALSE(state.update(10.0, true, true));
  EXPECT_TRUE(state.update(10.1, false, false));
  EXPECT_TRUE(state.update(20.0, false, false)); // missing updates cannot count as clear
  EXPECT_TRUE(state.update(1.0, false, false));
  EXPECT_TRUE(state.update(2.0, false, false));
  EXPECT_TRUE(state.update(3.0, false, false));
  EXPECT_FALSE(state.update(4.0, false, false));
}

TEST(BoundaryClearanceConfirmation, BriefStopArmsWithoutColdReoptimization) {
  using autoware::path_optimizer::isStoppedForBoundaryConfirmation;
  autoware::path_optimizer::SettledStopState cold_retry;
  autoware::path_optimizer::BoundaryClearanceConfirmation confirmation;
  EXPECT_FALSE(cold_retry.update(0.0, 0.001, 0.001));
  EXPECT_TRUE(isStoppedForBoundaryConfirmation(0.001, 0.001));
  EXPECT_FALSE(confirmation.update(0.0, true, isStoppedForBoundaryConfirmation(0.001, 0.001)));
  EXPECT_TRUE(confirmation.update(0.1, false, false));
  EXPECT_TRUE(confirmation.update(0.9, false, false));
  EXPECT_TRUE(confirmation.update(1.7, false, false));
  EXPECT_TRUE(confirmation.update(2.5, false, false));
  EXPECT_FALSE(confirmation.update(3.2, false, false));
  EXPECT_FALSE(isStoppedForBoundaryConfirmation(0.051, 0.0));
  EXPECT_FALSE(isStoppedForBoundaryConfirmation(0.0, 0.011));
  EXPECT_FALSE(isStoppedForBoundaryConfirmation(std::numeric_limits<double>::quiet_NaN(), 0.0));
}
