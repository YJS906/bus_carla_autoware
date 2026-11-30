#include "autoware/mpc_lateral_controller/mpc_utils.hpp"
#include <gtest/gtest.h>
#include <cmath>
namespace mpc = autoware::motion::control::mpc_lateral_controller;

TEST(ForwardCurvature, LaterTighterTurnDoesNotReverseCurrentTurn)
{
  // Independent geometric reference: the road turns right everywhere. Its
  // curvature is -0.04 at the ego and becomes -0.18 only 1.2 m ahead.
  // Extrapolating two long circle fits backward can invent a left turn.
  mpc::MPCTrajectory trajectory;
  double x = 0., y = 0.;
  const auto heading = [](double s) { return -.04*s - .14*std::max(0., s-1.2); };
  for (int i = 0; i <= 60; ++i) {
    const double s = i*.1;
    if (i) {
      for (int j = 0; j < 100; ++j) {
        const double theta = heading(s-.1+(j+.5)*.001);
        x += .001*std::cos(theta);
        y += .001*std::sin(theta);
      }
    }
    trajectory.push_back(x,y,0.,heading(s),1.1,0.,0.,i*.1);
  }
  const auto estimated = mpc::MPCUtils::calcForwardTrajectoryCurvature(15, trajectory, 0);
  EXPECT_NEAR(estimated.front(), -.04, .003);
  EXPECT_LT(estimated.front(), 0.);
}

TEST(ForwardCurvature, TransitionCurvatureBelongsToCurrentPosition)
{
  // Euler spirals have known curvature k(s)=k0+gradient*s. A circular-only
  // regression cannot detect copying a future curvature back to the ego.
  for (const double gradient : {-0.03, 0.03}) {
    mpc::MPCTrajectory trajectory;
    constexpr double k0 = 0.12, ds = 0.1;
    double x = 0., y = 0.;
    const auto heading = [&](double s) { return k0*s + .5*gradient*s*s; };
    for (int i = 0; i <= 100; ++i) {
      const double s = (i-30)*ds;
      if (i) {
        // Simpson integration over small substeps supplies an independent
        // analytic-curvature reference, without using circle fitting.
        constexpr int steps = 20;
        for (int j = 0; j < steps; ++j) {
          const double a = s-ds+j*ds/steps, b = a+ds/steps, m = .5*(a+b);
          x += (b-a)/6*(std::cos(heading(a))+4*std::cos(heading(m))+std::cos(heading(b)));
          y += (b-a)/6*(std::sin(heading(a))+4*std::sin(heading(m))+std::sin(heading(b)));
        }
      }
      trajectory.push_back(x,y,0.,heading(s),1.3,0.,0.,i*.05);
    }
    const auto estimated = mpc::MPCUtils::calcForwardTrajectoryCurvature(15, trajectory, 30);
    EXPECT_NEAR(estimated.at(30), k0, .003) << "gradient=" << gradient;
    EXPECT_NEAR(estimated.at(35), k0+gradient*.5, .003) << "gradient=" << gradient;
  }
}

TEST(ForwardCurvature, LocalEstimateIsRigidTransformInvariant)
{
  mpc::MPCTrajectory plain, transformed;
  constexpr double rotation = 1.17;
  for (int i = 0; i < 80; ++i) {
    const double x = .1*i, y = -.02*x*x - .001*x*x*x;
    plain.push_back(x,y,0.,0.,1.,0.,0.,i*.1);
    transformed.push_back(1000.+std::cos(rotation)*x-std::sin(rotation)*y,
      -500.+std::sin(rotation)*x+std::cos(rotation)*y,0.,rotation,1.,0.,0.,i*.1);
  }
  const auto a = mpc::MPCUtils::calcForwardTrajectoryCurvature(15,plain,0);
  const auto b = mpc::MPCUtils::calcForwardTrajectoryCurvature(15,transformed,0);
  for (size_t i=0; i<15; ++i) EXPECT_NEAR(a[i],b[i],1e-8);
  EXPECT_NEAR(a.front(),-.04,.001);
}

TEST(ForwardCurvature, SameDirectionLocalTurnsDoNotReverse)
{
  for (const double sign : {-1.,1.}) {
    for (const double onset : {.2,.4,.6,.8,1.,1.2,1.5}) {
      mpc::MPCTrajectory trajectory;
      double x=0.,y=0.;
      for (int i=0; i<70; ++i) {
        if (i) for (int j=0; j<100; ++j) {
          const double s=(i-1)*.1+(j+.5)*.001;
          const double angle=sign*(.04*s+.14*std::max(0.,s-onset));
          x+=.001*std::cos(angle); y+=.001*std::sin(angle);
        }
        trajectory.push_back(x,y,0.,0.,1.,0.,0.,i*.1);
      }
      const auto k=mpc::MPCUtils::calcForwardTrajectoryCurvature(15,trajectory,0);
      for (size_t i=0;i<15;++i) EXPECT_GT(sign*k[i],0.) << "onset=" << onset;
    }
  }
}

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
