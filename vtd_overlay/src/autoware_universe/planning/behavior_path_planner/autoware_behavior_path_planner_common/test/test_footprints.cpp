// Copyright 2024 TIER IV, Inc.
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

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/footprints.hpp"

#include <autoware_test_utils/autoware_test_utils.hpp>

#include <gtest/gtest.h>

using autoware::test_utils::createPose;
using autoware_utils::Point2d;
using autoware_utils::Polygon2d;

constexpr auto epsilon = 1e-6;

TEST(FootprintTest, translate_polygon)
{
  using autoware::behavior_path_planner::drivable_area_expansion::translate_polygon;

  Polygon2d polygon;
  polygon.outer() = {
    Point2d{0.0, 0.0}, Point2d{1.0, 0.0}, Point2d{1.0, 1.0}, Point2d{0.0, 1.0}, Point2d{0.0, 0.0}};

  Polygon2d translated_polygon = translate_polygon(polygon, 1.0, 2.0);

  ASSERT_EQ(translated_polygon.outer().size(), 5);
  EXPECT_NEAR(translated_polygon.outer().at(0).x(), 1.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(0).y(), 2.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(1).x(), 2.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(1).y(), 2.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(2).x(), 2.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(2).y(), 3.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(3).x(), 1.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(3).y(), 3.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(4).x(), 1.0, epsilon);
  EXPECT_NEAR(translated_polygon.outer().at(4).y(), 2.0, epsilon);
}

TEST(FootprintTest, create_footprint)
{
  using autoware::behavior_path_planner::drivable_area_expansion::create_footprint;

  Polygon2d base_footprint;
  base_footprint.outer() = {
    Point2d{1.0, 1.0}, Point2d{2.0, 1.0}, Point2d{2.0, 2.0}, Point2d{1.0, 2.0}, Point2d{1.0, 1.0}};

  // Condition: without rotation
  auto pose = createPose(1.0, 2.0, 0.0, 0.0, 0.0, 0.0);
  auto footprint = create_footprint(pose, base_footprint);
  ASSERT_EQ(footprint.outer().size(), 5);
  EXPECT_NEAR(footprint.outer().at(0).x(), 2.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(0).y(), 3.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(1).x(), 3.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(1).y(), 3.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(2).x(), 3.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(2).y(), 4.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(3).x(), 2.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(3).y(), 4.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(4).x(), 2.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(4).y(), 3.0, epsilon);

  // Condition: with rotation
  pose = createPose(1.0, 2.0, 0.0, 0.0, 0.0, M_PI_2);
  footprint = create_footprint(pose, base_footprint);
  ASSERT_EQ(footprint.outer().size(), 5);
  EXPECT_NEAR(footprint.outer().at(0).x(), 0.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(0).y(), 3.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(1).x(), 0.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(1).y(), 4.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(2).x(), -1.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(2).y(), 4.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(3).x(), -1.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(3).y(), 3.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(4).x(), 0.0, epsilon);
  EXPECT_NEAR(footprint.outer().at(4).y(), 3.0, epsilon);
}

TEST(FootprintTest, create_object_footprints)
{
  using autoware::behavior_path_planner::drivable_area_expansion::create_object_footprints;

  autoware_perception_msgs::msg::PredictedObjects objects;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.0;
  object.shape.dimensions.y = 2.0;

  // Add a predicted path
  autoware_perception_msgs::msg::PredictedPath path;
  auto pose = createPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  path.path.push_back(pose);
  object.kinematics.predicted_paths.push_back(path);

  objects.objects.push_back(object);

  autoware::behavior_path_planner::drivable_area_expansion::DrivableAreaExpansionParameters params;
  params.object_exclusion.exclude_static = false;
  params.object_exclusion.exclude_dynamic = false;
  params.object_exclusion.front_offset = 0.5;
  params.object_exclusion.rear_offset = 0.5;
  params.object_exclusion.left_offset = 0.5;
  params.object_exclusion.right_offset = 0.5;

  // Condition: doesn't avoid dynamic objects
  auto footprints = create_object_footprints(objects, params);
  EXPECT_TRUE(footprints.empty());

  // Condition: single object and single point path
  params.object_exclusion.exclude_dynamic = true;
  footprints = create_object_footprints(objects, params);

  ASSERT_EQ(footprints.size(), 1);
  ASSERT_EQ(footprints.front().outer().size(), 5);

  EXPECT_NEAR(footprints.front().outer().at(0).x(), 2.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(0).y(), 1.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(1).x(), 2.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(1).y(), -1.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(2).x(), -2.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(2).y(), -1.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(3).x(), -2.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(3).y(), 1.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(4).x(), 2.5, epsilon);
  EXPECT_NEAR(footprints.front().outer().at(4).y(), 1.5, epsilon);
}

TEST(FootprintTest, FollowingPredictionDoesNotEraseEgoCorridor)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  DrivableAreaExpansionParameters params;
  params.object_exclusion.exclude_dynamic = true;
  params.object_exclusion.front_offset = 0.75;
  params.object_exclusion.rear_offset = 0.75;
  params.object_exclusion.left_offset = 0.75;
  params.object_exclusion.right_offset = 0.75;
  params.vehicle_info.vehicle_width_m = 4.04;
  params.vehicle_info.rear_overhang_m = 3.0;
  const auto ego = createPose(0., 0., 0., 0., 0., 0.);
  const std::vector<geometry_msgs::msg::Pose> lane{
    createPose(-30., 0., 0., 0., 0., 0.), createPose(30., 0., 0., 0., 0., 0.)};
  autoware_perception_msgs::msg::PredictedObjects objects;
  autoware_perception_msgs::msg::PredictedObject object;
  autoware_perception_msgs::msg::ObjectClassification classification;
  classification.label = classification.CAR;
  classification.probability = 1.;
  object.classification = {classification};
  object.shape.dimensions.x = 4.;
  object.shape.dimensions.y = 2.;
  object.kinematics.initial_pose_with_covariance.pose = createPose(-10., 0., 0., 0., 0., 0.);
  autoware_perception_msgs::msg::PredictedPath prediction;
  prediction.path = {ego, createPose(10., 0., 0., 0., 0., 0.)};
  prediction.confidence = 1.;
  object.kinematics.predicted_paths = {prediction};
  objects.objects = {object};
  auto footprints = create_object_footprints(objects, params, ego, lane);
  EXPECT_TRUE(footprints.empty());
  EXPECT_DOUBLE_EQ(objects.objects.front().shape.dimensions.x, 4.);
  EXPECT_DOUBLE_EQ(
    objects.objects.front().kinematics.initial_pose_with_covariance.pose.position.x, -10.);
  // The unmodified prediction remains available to collision and lane-change checks.
  EXPECT_EQ(objects.objects.front().kinematics.predicted_paths.front().path.size(), 2U);

  for (const auto & pose : {
      createPose(-4., 3.5, 0., 0., 0., 0.),  // adjacent rear overlaps longitudinal safety gap
      createPose(10., 3.5, 0., 0., 0., 0.),  // adjacent front vehicle
      createPose(-10., 0., 0., 0., 0., 3.141592653589793),  // opposite heading
      createPose(-4., 0., 0., 0., 0., 0.),  // safety envelope overlaps ego rear
      createPose(10., 0., 0., 0., 0., 0.)}) {  // lead vehicle
    objects.objects.front().kinematics.initial_pose_with_covariance.pose = pose;
    EXPECT_EQ(create_object_footprints(objects, params, ego, lane).size(),
      pose == prediction.path.back() ? 2U : 3U);
  }
  // A parallel adjacent follower must not rewrite the historical corridor either.
  objects.objects.front().kinematics.initial_pose_with_covariance.pose =
    createPose(-10., 3.5, 0., 0., 0., 0.);
  EXPECT_TRUE(create_object_footprints(objects, params, ego, lane).empty());
  // A turn by ego does not reclassify a straight-following vehicle as crossing.
  objects.objects = {object};
  const std::vector<geometry_msgs::msg::Pose> turning_lane{
    lane.front(), ego, createPose(0., 20., 0., 0., 0., 1.5707963267948966)};
  EXPECT_EQ(create_object_footprints(objects, params,
    createPose(0., 5., 0., 0., 0., 1.5707963267948966), turning_lane).size(), 0U);
  objects.objects.front().classification.front().label = classification.PEDESTRIAN;
  EXPECT_EQ(create_object_footprints(objects, params, ego, lane).size(), 3U);
  // Missing predictions never remove the current physical object.
  objects.objects.front().kinematics.predicted_paths.clear();
  EXPECT_EQ(create_object_footprints(objects, params, ego, lane).size(), 1U);
}

TEST(FootprintTest, RoadGeometryKeepsCurrentAndNearTermCrossingPredictions)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  DrivableAreaExpansionParameters params;
  params.object_exclusion.exclude_dynamic = true;
  params.vehicle_info.vehicle_width_m = 4.04;
  params.vehicle_info.rear_overhang_m = 3.0;
  const auto ego = createPose(0., 0., 0., 0., 0., 0.);
  const std::vector<geometry_msgs::msg::Pose> lane{
    createPose(-30., 0., 0., 0., 0., 0.), createPose(30., 0., 0., 0., 0., 0.)};
  autoware_perception_msgs::msg::PredictedObjects objects;
  autoware_perception_msgs::msg::PredictedObject object;
  autoware_perception_msgs::msg::ObjectClassification classification;
  classification.label = classification.CAR;
  classification.probability = 1.;
  object.classification = {classification};
  object.shape.dimensions.x = 4.; object.shape.dimensions.y = 2.;
  object.kinematics.initial_pose_with_covariance.pose = createPose(10., 0., 0., 0., 0., 1.57);
  autoware_perception_msgs::msg::PredictedPath prediction;
  prediction.time_step.sec = 1;
  for (int i = 0; i < 7; ++i) prediction.path.push_back(createPose(10., i, 0., 0., 0., 1.57));
  object.kinematics.predicted_paths = {prediction}; objects.objects = {object};
  EXPECT_EQ(create_object_footprints(objects, params, ego, lane).size(), 4U);
  EXPECT_EQ(objects.objects.front().kinematics.predicted_paths.front().path.size(), 7U);
  objects.objects.front().classification.front().label = classification.PEDESTRIAN;
  EXPECT_EQ(create_object_footprints(objects, params, ego, lane).size(), 4U);
  EXPECT_EQ(create_object_footprints(objects, params).size(), 7U);
  objects.objects.front().classification.front().label = classification.UNKNOWN;
  EXPECT_EQ(create_object_footprints(objects, params, ego, lane).size(), 7U);
  objects.objects.front().classification.front().label = classification.CAR;
  objects.objects.front().kinematics.predicted_paths.front().time_step.sec = 0;
  EXPECT_EQ(create_object_footprints(objects, params, ego, lane).size(), 7U);
}

TEST(FootprintTest, DuplicateBranchesKeepEveryDistinctPoseAndObjectMargin)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  DrivableAreaExpansionParameters params;
  params.object_exclusion.exclude_dynamic = true;
  params.object_exclusion.front_offset = 0.75;
  params.object_exclusion.rear_offset = 0.75;
  params.object_exclusion.left_offset = 0.75;
  params.object_exclusion.right_offset = 0.75;
  autoware_perception_msgs::msg::PredictedObjects objects;
  autoware_perception_msgs::msg::PredictedObject object;
  object.shape.dimensions.x = 4.0; object.shape.dimensions.y = 2.0;
  const auto pose = createPose(10., 0., 0., 0., 0., 0.);
  const auto close_pose = createPose(10. + 1e-8, 0., 0., 0., 0., 0.);
  const auto turn_pose = createPose(10., 0., 0., 0., 0., 0.1);
  object.kinematics.initial_pose_with_covariance.pose = pose;
  autoware_perception_msgs::msg::PredictedPath prediction;
  prediction.path = {pose, pose, close_pose, turn_pose, turn_pose};
  object.kinematics.predicted_paths = {prediction, prediction, prediction};
  objects.objects = {object};
  const auto footprints = create_object_footprints(objects, params);
  ASSERT_EQ(footprints.size(), 3U);
  // Compare the exact protected corners to an independent no-duplicates input.
  object.kinematics.predicted_paths.front().path = {pose, close_pose, turn_pose};
  object.kinematics.predicted_paths.resize(1);
  autoware_perception_msgs::msg::PredictedObjects unique;
  unique.objects = {object};
  const auto expected = create_object_footprints(unique, params);
  ASSERT_EQ(footprints.size(), expected.size());
  for (size_t i = 0; i < footprints.size(); ++i) {
    ASSERT_EQ(footprints[i].outer().size(), expected[i].outer().size());
    for (size_t j = 0; j < footprints[i].outer().size(); ++j) {
      EXPECT_DOUBLE_EQ(footprints[i].outer()[j].x(), expected[i].outer()[j].x());
      EXPECT_DOUBLE_EQ(footprints[i].outer()[j].y(), expected[i].outer()[j].y());
    }
  }
  EXPECT_DOUBLE_EQ(footprints.front().outer().front().x(), 12.75);
  EXPECT_DOUBLE_EQ(footprints.front().outer().front().y(), 1.75);
  // A second object at the same pose keeps its own larger physical envelope.
  object.shape.dimensions.y = 4.0;
  objects.objects.push_back(object);
  const auto different_objects = create_object_footprints(objects, params);
  ASSERT_EQ(different_objects.size(), 6U);
  EXPECT_DOUBLE_EQ(different_objects[3].outer().front().y(), 2.75);
  EXPECT_EQ(objects.objects.front().kinematics.predicted_paths.size(), 3U);
  EXPECT_EQ(objects.objects.front().kinematics.predicted_paths.front().path.size(), 5U);
}


TEST(FootprintTest, StationaryPedestrianDistantBranchDoesNotOccupyCurrentRoad)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  DrivableAreaExpansionParameters params;
  params.object_exclusion.exclude_dynamic = true;
  params.object_exclusion.front_offset = 0.75;
  params.object_exclusion.rear_offset = 0.75;
  params.object_exclusion.left_offset = 0.75;
  params.object_exclusion.right_offset = 0.75;
  const auto ego = createPose(0., 0., 0., 0., 0., 0.);
  const std::vector<geometry_msgs::msg::Pose> lane{ego, createPose(30., 0., 0., 0., 0., 0.)};
  autoware_perception_msgs::msg::PredictedObjects objects;
  autoware_perception_msgs::msg::PredictedObject object;
  autoware_perception_msgs::msg::ObjectClassification classification;
  classification.label = classification.PEDESTRIAN;
  classification.probability = 1.;
  object.classification = {classification};
  object.shape.dimensions.x = 0.375;
  object.shape.dimensions.y = 0.375;
  const auto set_branch = [&](double start) {
    object.kinematics.initial_pose_with_covariance.pose = createPose(start, 0., 0., 0., 0., 0.);
    autoware_perception_msgs::msg::PredictedPath prediction;
    prediction.time_step.nanosec = 500000000;
    for (int i = 0; i <= 20; ++i) {
      prediction.path.push_back(createPose(start - 0.7*i, 0., 0., 0., 0., 0.));
    }
    object.kinematics.predicted_paths = {prediction};
    objects.objects = {object};
  };
  const auto covers_origin = [](const auto & footprints) {
    return std::any_of(footprints.begin(), footprints.end(), [](const auto & footprint) {
      // The fixture rectangles are axis aligned; inspect their actual protected
      // extents independently of the geometry operation being exercised.
      const auto & points = footprint.outer();
      const auto xs = std::minmax_element(points.begin(), points.end(),
        [](const auto & a, const auto & b) { return a.x() < b.x(); });
      const auto ys = std::minmax_element(points.begin(), points.end(),
        [](const auto & a, const auto & b) { return a.y() < b.y(); });
      return xs.first->x() <= 0. && xs.second->x() >= 0. &&
        ys.first->y() <= 0. && ys.second->y() >= 0.;
    });
  };
  // Reproduces a stopped pedestrian's alternative 9.5--10 s walking branch
  // intersecting the current bus, even though its physical body is 13 m away.
  set_branch(13.);
  EXPECT_TRUE(covers_origin(create_object_footprints(objects, params)));
  const auto near_term = create_object_footprints(objects, params, ego, lane);
  EXPECT_EQ(near_term.size(), 7U);
  EXPECT_FALSE(covers_origin(near_term));
  EXPECT_EQ(objects.objects.front().kinematics.predicted_paths.front().path.size(), 21U);
  EXPECT_DOUBLE_EQ(near_term.front().outer().front().x(), 13.9375);
  // A pedestrian that can reach the current lane within the horizon remains
  // protected even if its measured instantaneous velocity is zero.
  set_branch(2.);
  EXPECT_TRUE(covers_origin(create_object_footprints(objects, params, ego, lane)));
  EXPECT_EQ(objects.objects.front().kinematics.predicted_paths.front().path.size(), 21U);
}

TEST(FootprintTest, AlternativeWalkingHypothesisIsNotStationaryRoadGeometry)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  DrivableAreaExpansionParameters params;
  params.object_exclusion.exclude_dynamic = true;
  params.object_exclusion.front_offset = params.object_exclusion.rear_offset = 0.75;
  params.object_exclusion.left_offset = params.object_exclusion.right_offset = 0.75;
  autoware_perception_msgs::msg::PredictedObjects objects;
  autoware_perception_msgs::msg::PredictedObject object;
  autoware_perception_msgs::msg::ObjectClassification cls;
  cls.label = cls.PEDESTRIAN; cls.probability = 1.; object.classification = {cls};
  object.shape.dimensions.x = object.shape.dimensions.y = 0.375;
  const auto pose = createPose(18.86, -9.86, 0., 0., 0., 0.);
  object.kinematics.initial_pose_with_covariance.pose = pose;
  autoware_perception_msgs::msg::PredictedPath stationary, walking;
  stationary.time_step.nanosec = walking.time_step.nanosec = 500000000;
  stationary.confidence = walking.confidence = 0.333333;
  for (int i = 0; i <= 20; ++i) {
    stationary.path.push_back(pose);
    walking.path.push_back(createPose(18.86, -9.86 + 0.695*i, 0., 0., 0., 0.));
  }
  object.kinematics.predicted_paths = {stationary, walking}; objects.objects = {object};
  const auto original = objects;
  const auto ego = createPose(9.7, -2.84, 0., 0., 0., 0.);
  const std::vector<geometry_msgs::msg::Pose> lane{ego, createPose(30., -2.84, 0., 0., 0., 0.)};
  const auto footprints = create_object_footprints(objects, params, ego, lane);
  ASSERT_EQ(footprints.size(), 1U);
  EXPECT_DOUBLE_EQ(footprints.front().outer().front().x(), 18.86 + 0.9375);
  EXPECT_DOUBLE_EQ(footprints.front().outer().front().y(), -9.86 + 0.9375);
  EXPECT_EQ(objects, original);  // temporal safety consumers retain both full branches
  // A turning-in-place hypothesis still protects every orientation at its
  // current position. Position equality must not discard an occupied body.
  objects.objects.front().kinematics.predicted_paths.front().path.back().orientation =
    createPose(0., 0., 0., 0., 0., 0.5).orientation;
  EXPECT_EQ(create_object_footprints(objects, params, ego, lane).size(), 2U);
  objects = original;
  EXPECT_GT(create_object_footprints(objects, params).size(), 1U);
  objects.objects.front().kinematics.initial_twist_with_covariance.twist.linear.y = 1.39;
  EXPECT_GT(create_object_footprints(objects, params, ego, lane).size(), 1U);
  objects = original;
  objects.objects.front().kinematics.predicted_paths.erase(
    objects.objects.front().kinematics.predicted_paths.begin());
  EXPECT_GT(create_object_footprints(objects, params, ego, lane).size(), 1U);
}

TEST(FootprintTest, VerticalSeparationRequiresKnownDisjointPhysicalEnvelopes)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  DrivableAreaExpansionParameters params;
  params.vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.63,0.3,5.6301,2.61668,1.67606,2.96652,0.78461,0.63896,4.25285,1.033);
  params.object_exclusion.exclude_dynamic = true;
  params.object_exclusion.front_offset = params.object_exclusion.rear_offset = 0.75;
  params.object_exclusion.left_offset = params.object_exclusion.right_offset = 0.75;
  auto ego = createPose(0.,0.,10.,0.,0.,0.);
  std::vector<geometry_msgs::msg::Pose> lane{ego,createPose(30.,0.,9.15,0.,0.,0.)};
  std::array<double,36> covariance{};
  covariance[14] = 0.01;
  autoware_perception_msgs::msg::PredictedObjects objects;
  objects.objects.resize(1);
  auto & object = objects.objects.front();
  autoware_perception_msgs::msg::ObjectClassification classification;
  classification.label = classification.CAR;
  classification.probability = 1.0;
  object.classification = {classification};
  object.shape.dimensions.x = 4.792;
  object.shape.dimensions.y = 2.163;
  object.shape.dimensions.z = 1.488;
  object.kinematics.initial_pose_with_covariance.pose = createPose(0.,0.,0.75,0.,0.,1.57);
  for (const auto i : {14,21,28,35})
    object.kinematics.initial_pose_with_covariance.covariance[i] = 0.0001;
  object.kinematics.initial_twist_with_covariance.covariance[14] = 0.0001;
  object.kinematics.initial_twist_with_covariance.twist.linear.x = 5.43;
  autoware_perception_msgs::msg::PredictedPath prediction;
  prediction.time_step.sec = 1;
  prediction.confidence = 1.;
  prediction.path.assign(4,object.kinematics.initial_pose_with_covariance.pose);
  object.kinematics.predicted_paths = {prediction};
  const auto footprints = [&]() {
    return create_object_footprints(objects,params,ego,lane,covariance);
  };
  EXPECT_TRUE(footprints().empty());
  // A descent far beyond the crossing must not lower the bridge here.
  lane.push_back(createPose(180.,0.,10.,0.,0.,0.));
  lane.push_back(createPose(250.,0.,0.,0.,0.,0.));
  EXPECT_TRUE(footprints().empty());
  // A return at ground level through the same XY still needs protection.
  lane.push_back(createPose(-180.,0.,0.,0.,0.,0.));
  EXPECT_FALSE(footprints().empty());
  lane.resize(2);
  EXPECT_FALSE(create_object_footprints(objects,params,ego,lane).empty());
  // A same-level vehicle and a possible ramp intersection retain all XY guards.
  object.kinematics.predicted_paths[0].path.back().position.z = 10.;
  EXPECT_FALSE(footprints().empty());
  object.kinematics.predicted_paths[0].path.back().position.z = 0.75;
  object.kinematics.initial_pose_with_covariance.pose.position.z = 10.;
  EXPECT_FALSE(footprints().empty());
  object.kinematics.initial_pose_with_covariance.pose.position.z = 0.75;
  lane.back().position.z = 0.;
  EXPECT_FALSE(footprints().empty());
  lane.back().position.z = 9.15;
  covariance[14] = 100.;
  EXPECT_FALSE(footprints().empty());
  covariance[14] = 0.01;
  object.shape.dimensions.z = 30.;
  EXPECT_FALSE(footprints().empty());
  object.shape.dimensions.z = 0.;
  EXPECT_FALSE(footprints().empty());
  object.shape.dimensions.z = 1.488;
  object.kinematics.initial_pose_with_covariance.covariance[14] = -1.;
  EXPECT_FALSE(footprints().empty());
}
