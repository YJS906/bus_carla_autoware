// Copyright 2026 Autoware contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/behavior_velocity_crosswalk_module/cleared_crosswalk.hpp"
#include "autoware/behavior_velocity_crosswalk_module/occupied_crosswalk.hpp"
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


TEST(OccupiedCrosswalk, LastPedestrianBodyMustLeaveTheCrossingOnTheSameRoad)
{
  autoware_perception_msgs::msg::PredictedObject object;
  object.classification.emplace_back().label = autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN;
  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 0.4;
  object.shape.dimensions.y = 0.4;
  object.shape.dimensions.z = 1.8;
  auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.orientation.w = 1.0;
  pose.position.x = 1.0;
  pose.position.y = 10.1;
  pose.position.z = 0.9;
  const auto crossing = box(0, -10, 3, 10);
  using autoware::behavior_velocity_planner::pedestrianOccupiesCrosswalk;
  EXPECT_TRUE(pedestrianOccupiesCrosswalk(object, crossing, 0.0, 4.25));
  pose.position.y = 10.3;
  EXPECT_FALSE(pedestrianOccupiesCrosswalk(object, crossing, 0.0, 4.25));
  pose.position.y = 0.0;
  EXPECT_FALSE(pedestrianOccupiesCrosswalk(object, crossing, 6.0, 4.25));
}

TEST(OccupiedCrosswalk, InvalidBrakingSolveAtRestRetainsTheObstructionStop)
{
  using autoware::behavior_velocity_planner::obstructionBrakingDistance;
  EXPECT_EQ(obstructionBrakingDistance(std::nullopt, -0.00361), 0.0);
  EXPECT_EQ(obstructionBrakingDistance(std::nullopt, 0.00585), 0.0);
  EXPECT_FALSE(obstructionBrakingDistance(std::nullopt, 0.5));
  EXPECT_EQ(obstructionBrakingDistance(1.2, 0.5), 1.2);
}
