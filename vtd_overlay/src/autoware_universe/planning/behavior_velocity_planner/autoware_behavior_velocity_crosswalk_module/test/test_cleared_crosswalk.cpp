// Copyright 2026 Autoware contributors
// Licensed under the Apache License, Version 2.0.
#include "autoware/behavior_velocity_crosswalk_module/cleared_crosswalk.hpp"
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <boost/geometry/algorithms/correct.hpp>
#include <gtest/gtest.h>
#include <limits>

namespace
{
using autoware_utils::Polygon2d;
using autoware::behavior_velocity_planner::hasFullyClearedCrosswalk;
Polygon2d box(double x0,double y0,double x1,double y1)
{
  Polygon2d result;
  result.outer()={{x0,y0},{x0,y1},{x1,y1},{x1,y0},{x0,y0}};
  boost::geometry::correct(result);return result;
}
const auto project=[](const auto & point){return point.x();};
}

TEST(ClearedCrosswalk, ApproachingAndTailOverlappingStillRequireObstructionCheck)
{
  const auto crossing=box(0,-10,3,10);
  EXPECT_FALSE(hasFullyClearedCrosswalk(box(-12,-2,-1,2),crossing,3.,project));
  EXPECT_FALSE(hasFullyClearedCrosswalk(box(2,-2,12,2),crossing,3.,project));
  EXPECT_FALSE(hasFullyClearedCrosswalk(box(3,-2,13,2),crossing,3.,project));
  EXPECT_TRUE(hasFullyClearedCrosswalk(box(3.1,-2,13.1,2),crossing,3.,project));
}

TEST(ClearedCrosswalk, ProjectionAloneCannotWaiveActualBodyOverlap)
{
  EXPECT_FALSE(hasFullyClearedCrosswalk(box(1,-2,11,2),box(0,-10,3,10),3.,
    [](const auto &){return 100.;}));
}

TEST(ClearedCrosswalk, AllCornersMustHavePassedOnCurvedPath)
{
  EXPECT_FALSE(hasFullyClearedCrosswalk(box(4,-2,14,2),box(0,-10,3,10),3.,
    [](const auto & point){return point.y()<0 ? 2. : 5.;}));
}

TEST(ClearedCrosswalk, InvalidProjectionRetainsCheck)
{
  EXPECT_FALSE(hasFullyClearedCrosswalk(box(4,-2,14,2),box(0,-10,3,10),3.,
    [](const auto &){return std::numeric_limits<double>::quiet_NaN();}));
}
