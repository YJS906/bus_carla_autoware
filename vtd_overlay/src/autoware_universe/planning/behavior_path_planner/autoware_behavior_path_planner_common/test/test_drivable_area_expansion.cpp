// Copyright 2023-2024 TIER IV, Inc.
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

#include "autoware/behavior_path_planner_common/data_manager.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/drivable_area_expansion.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/path_projection.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/map_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/types.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>

#include <gtest/gtest.h>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/geometry/algorithms/area.hpp>
#include <lanelet2_core/LaneletMap.h>

#include <memory>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <random>

using autoware::behavior_path_planner::drivable_area_expansion::LineString2d;
using autoware::behavior_path_planner::drivable_area_expansion::Point2d;
using autoware::behavior_path_planner::drivable_area_expansion::Segment2d;
constexpr auto eps = 1e-9;

TEST(DrivableAreaExpansion, ObjectBroadPhaseMatchesUnboundedExactChecks)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::mt19937 rng(20261103);
  std::uniform_real_distribution<double> xy(-40.0, 40.0);
  for (const auto side : {LEFT, RIGHT}) {
    for (int trial = 0; trial < 40; ++trial) {
      std::vector<Point> bound(12);
      for (size_t i = 0; i < bound.size(); ++i) {
        bound[i].x = 1000000.0 + 2.0 * i;
        bound[i].y = -2000000.0 + std::sin(i * 0.25);
      }
      std::vector<Polygon2d> objects;
      for (int object = 0; object < 40; ++object) {
        const double x = bound.front().x + xy(rng), y = bound.front().y + xy(rng);
        Polygon2d polygon;
        polygon.outer() = {{x-2, y-1}, {x-2, y+1}, {x+2, y+1}, {x+2, y-1}, {x-2, y-1}};
        objects.push_back(polygon);
      }
      SegmentRtree lines;
      DrivableAreaExpansionParameters params;
      params.max_expansion_distance = 0.0;  // no broad-phase pruning
      const auto exact = calculate_maximum_distance(bound, lines, objects, params, side);
      params.max_expansion_distance = 3.5;
      const auto bounded = calculate_maximum_distance(bound, lines, objects, params, side);
      for (size_t i = 0; i < exact.size(); ++i) {
        EXPECT_DOUBLE_EQ(bounded[i], std::min(3.5, exact[i]));
      }
    }
  }
}

TEST(DrivableAreaExpansionProjection, PointToSegment)
{
  using autoware::behavior_path_planner::drivable_area_expansion::point_to_segment_projection;

  {
    Point2d query(1.0, 1.0);
    Segment2d segment(Point2d(0.0, 0.0), Point2d(10.0, 0.0));
    const auto projection = point_to_segment_projection(query, segment.first, segment.second);
    EXPECT_NEAR(projection.distance, 1.0, eps);
    EXPECT_NEAR(projection.point.x(), 1.0, eps);
    EXPECT_NEAR(projection.point.y(), 0.0, eps);
  }
  {
    Point2d query(-1.0, 1.0);
    Segment2d segment(Point2d(0.0, 0.0), Point2d(10.0, 0.0));
    const auto projection = point_to_segment_projection(query, segment.first, segment.second);
    EXPECT_NEAR(projection.distance, std::sqrt(2), eps);
    EXPECT_NEAR(projection.point.x(), 0.0, eps);
    EXPECT_NEAR(projection.point.y(), 0.0, eps);
  }
  {
    Point2d query(11.0, 1.0);
    Segment2d segment(Point2d(0.0, 0.0), Point2d(10.0, 0.0));
    const auto projection = point_to_segment_projection(query, segment.first, segment.second);
    EXPECT_NEAR(projection.distance, std::sqrt(2), eps);
    EXPECT_NEAR(projection.point.x(), 10.0, eps);
    EXPECT_NEAR(projection.point.y(), 0.0, eps);
  }
  {
    Point2d query(5.0, -5.0);
    Segment2d segment(Point2d(0.0, 0.0), Point2d(10.0, 0.0));
    const auto projection = point_to_segment_projection(query, segment.first, segment.second);
    EXPECT_NEAR(projection.distance, 5.0, eps);
    EXPECT_NEAR(projection.point.x(), 5.0, eps);
    EXPECT_NEAR(projection.point.y(), 0.0, eps);
  }
  {
    Point2d query(5.0, -5.0);
    Segment2d segment(Point2d(0.0, 0.0), Point2d(0.0, -10.0));
    const auto projection = point_to_segment_projection(query, segment.first, segment.second);
    EXPECT_NEAR(projection.distance, 5.0, eps);
    EXPECT_NEAR(projection.point.x(), 0.0, eps);
    EXPECT_NEAR(projection.point.y(), -5.0, eps);
  }
  {
    Point2d query(5.0, 5.0);
    Segment2d segment(Point2d(2.5, 7.5), Point2d(7.5, 2.5));
    const auto projection = point_to_segment_projection(query, segment.first, segment.second);
    EXPECT_NEAR(projection.distance, 0.0, eps);
    EXPECT_NEAR(projection.point.x(), 5.0, eps);
    EXPECT_NEAR(projection.point.y(), 5.0, eps);
  }
  {
    Point2d query(0.0, 0.0);
    Segment2d segment(Point2d(2.5, 7.5), Point2d(7.5, 2.5));
    const auto projection = point_to_segment_projection(query, segment.first, segment.second);
    EXPECT_NEAR(projection.distance, std::sqrt(50), eps);
    EXPECT_NEAR(projection.point.x(), 5.0, eps);
    EXPECT_NEAR(projection.point.y(), 5.0, eps);
  }
}

TEST(DrivableAreaExpansionProjection, PointToLinestring)
{
  using autoware::behavior_path_planner::drivable_area_expansion::point_to_linestring_projection;

  LineString2d ls = {
    Point2d(0.0, 0.0), Point2d(10.0, 0.0), Point2d(10.0, 10.0), Point2d(0.0, 10.0),
    Point2d(5.0, 5.0)};
  {
    Point2d query(0.0, 0.0);
    const auto projection = point_to_linestring_projection(query, ls);
    EXPECT_NEAR(projection.arc_length, 0.0, eps);
    EXPECT_NEAR(projection.distance, 0.0, eps);
    EXPECT_NEAR(projection.projected_point.x(), 0.0, eps);
    EXPECT_NEAR(projection.projected_point.y(), 0.0, eps);
  }
  {
    Point2d query(2.0, 1.0);
    const auto projection = point_to_linestring_projection(query, ls);
    EXPECT_NEAR(projection.arc_length, 2.0, eps);
    EXPECT_NEAR(projection.distance, 1.0, eps);
    EXPECT_NEAR(projection.projected_point.x(), 2.0, eps);
    EXPECT_NEAR(projection.projected_point.y(), 0.0, eps);
  }
  {
    Point2d query(0.0, 5.0);
    const auto projection = point_to_linestring_projection(query, ls);
    EXPECT_NEAR(projection.arc_length, 30.0 + std::sqrt(2.5 * 2.5 * 2), eps);
    EXPECT_NEAR(projection.distance, std::sqrt(2.5 * 2.5 * 2), eps);
    EXPECT_NEAR(projection.projected_point.x(), 2.5, eps);
    EXPECT_NEAR(projection.projected_point.y(), 7.5, eps);
  }
}

TEST(DrivableAreaExpansionProjection, LinestringToPoint)
{
  using autoware::behavior_path_planner::drivable_area_expansion::linestring_to_point_projection;

  LineString2d ls = {
    Point2d(0.0, 0.0), Point2d(10.0, 0.0), Point2d(10.0, 10.0), Point2d(0.0, 10.0),
    Point2d(5.0, 5.0)};
  for (auto arc_length = 0.0; arc_length <= 10.0; arc_length += 1.0) {
    const auto projection = linestring_to_point_projection(ls, arc_length, 0.0);
    EXPECT_NEAR(projection.first.x(), arc_length, eps);
    EXPECT_NEAR(projection.first.y(), 0.0, eps);
    EXPECT_NEAR(projection.second.x(), arc_length, eps);
    EXPECT_NEAR(projection.second.y(), 0.0, eps);
  }
  for (auto arc_length = 11.0; arc_length <= 20.0; arc_length += 1.0) {
    const auto projection = linestring_to_point_projection(ls, arc_length, 0.0);
    EXPECT_NEAR(projection.first.x(), 10.0, eps);
    EXPECT_NEAR(projection.first.y(), arc_length - 10.0, eps);
    EXPECT_NEAR(projection.second.x(), 10.0, eps);
    EXPECT_NEAR(projection.second.y(), arc_length - 10.0, eps);
  }
  for (auto arc_length = 21.0; arc_length <= 30.0; arc_length += 1.0) {
    const auto projection = linestring_to_point_projection(ls, arc_length, 0.0);
    EXPECT_NEAR(projection.first.x(), 10.0 + (20 - arc_length), eps);
    EXPECT_NEAR(projection.first.y(), 10.0, eps);
    EXPECT_NEAR(projection.second.x(), 10.0 + (20 - arc_length), eps);
    EXPECT_NEAR(projection.second.y(), 10.0, eps);
  }
}

TEST(DrivableAreaExpansionProjection, InverseProjection)
{
  using autoware::behavior_path_planner::drivable_area_expansion::linestring_to_point_projection;
  using autoware::behavior_path_planner::drivable_area_expansion::point_to_linestring_projection;

  LineString2d ls = {
    Point2d(0.0, 0.0), Point2d(10.0, 0.0), Point2d(10.0, 10.0), Point2d(0.0, 10.0),
    Point2d(5.0, 5.0)};

  for (auto x = 0.0; x < 10.0; x += 0.1) {
    for (auto y = 0.0; x < 10.0; x += 0.1) {
      Point2d p(x, y);
      const auto projection = point_to_linestring_projection(p, ls);
      const auto inverse =
        linestring_to_point_projection(ls, projection.arc_length, projection.distance);
      EXPECT_NEAR(inverse.second.x(), p.x(), eps);
      EXPECT_NEAR(inverse.second.y(), p.y(), eps);
    }
  }
}

TEST(DrivableAreaExpansionProjection, expand_drivable_area)
{
  autoware::behavior_path_planner::drivable_area_expansion::DrivableAreaExpansionParameters params;
  autoware::behavior_path_planner::drivable_area_expansion::PredictedObjects dynamic_objects;
  lanelet::LaneletMapPtr empty_lanelet_map_ptr = std::make_shared<lanelet::LaneletMap>();
  autoware_map_msgs::msg::LaneletMapBin map =
    autoware::experimental::lanelet2_utils::to_autoware_map_msgs(empty_lanelet_map_ptr);
  autoware::route_handler::RouteHandler route_handler(map);
  lanelet::ConstLanelets path_lanes = {};
  autoware::behavior_path_planner::drivable_area_expansion::PathWithLaneId path;
  {  // Simple path with Y=0 and X = 0, 1, 2
    autoware::behavior_path_planner::drivable_area_expansion::PathWithLaneId::_points_type::
      value_type p;
    p.point.pose.position.x = 0.0;
    p.point.pose.position.y = 0.0;
    path.points.push_back(p);
    p.point.pose.position.x = 1.0;
    path.points.push_back(p);
    p.point.pose.position.x = 2.0;
    path.points.push_back(p);
  }
  {  // Left bound at Y = 1, Right bound at Y = -1
    autoware::behavior_path_planner::drivable_area_expansion::Point pl;
    autoware::behavior_path_planner::drivable_area_expansion::Point pr;
    pl.y = 1.0;
    pr.y = -1.0;
    pl.x = 0.0;
    pr.x = 0.0;
    path.left_bound.push_back(pl);
    path.right_bound.push_back(pr);
    pl.x = 1.0;
    pr.x = 1.0;
    path.left_bound.push_back(pl);
    path.right_bound.push_back(pr);
    pl.x = 2.0;
    pr.x = 2.0;
    path.left_bound.push_back(pl);
    path.right_bound.push_back(pr);
  }
  {  // parameters
    params.enabled = true;
    params.object_exclusion.exclude_dynamic = false;
    params.avoid_linestring_dist = 0.0;
    params.avoid_linestring_types = {};
    params.max_expansion_distance = 0.0;  // means no limit
    params.max_path_arc_length = 0.0;     // means no limit
    params.resample_interval = 1.0;
    // 2m x 4m ego footprint
    params.vehicle_info.front_overhang_m = 0.0;
    params.vehicle_info.wheel_base_m = 2.0;
    params.vehicle_info.vehicle_width_m = 2.0;
  }
  autoware::behavior_path_planner::PlannerData planner_data;
  planner_data.drivable_area_expansion_parameters = params;
  planner_data.dynamic_object =
    std::make_shared<autoware::behavior_path_planner::drivable_area_expansion::PredictedObjects>(
      dynamic_objects);
  planner_data.self_odometry = std::make_shared<nav_msgs::msg::Odometry>();
  planner_data.route_handler =
    std::make_shared<autoware::route_handler::RouteHandler>(route_handler);
  autoware::behavior_path_planner::drivable_area_expansion::expand_drivable_area(
    path, std::make_shared<autoware::behavior_path_planner::PlannerData>(planner_data));
  // unchanged path points
  ASSERT_EQ(path.points.size(), 3ul);
  for (auto i = 0.0; i < path.points.size(); ++i) {
    EXPECT_NEAR(path.points[i].point.pose.position.x, i, eps);
    EXPECT_NEAR(path.points[i].point.pose.position.y, 0.0, eps);
  }
  // straight path: no expansion
  // expanded left bound
  ASSERT_EQ(path.left_bound.size(), 3ul);
  EXPECT_NEAR(path.left_bound[0].x, 0.0, eps);
  EXPECT_NEAR(path.left_bound[0].y, 1.0, eps);
  EXPECT_NEAR(path.left_bound[1].x, 1.0, eps);
  EXPECT_NEAR(path.left_bound[1].y, 1.0, eps);
  EXPECT_NEAR(path.left_bound[2].x, 2.0, eps);
  EXPECT_NEAR(path.left_bound[2].y, 1.0, eps);
  // expanded right bound
  ASSERT_EQ(path.right_bound.size(), 3ul);
  EXPECT_NEAR(path.right_bound[0].x, 0.0, eps);
  EXPECT_NEAR(path.right_bound[0].y, -1.0, eps);
  EXPECT_NEAR(path.right_bound[1].x, 1.0, eps);
  EXPECT_NEAR(path.right_bound[1].y, -1.0, eps);
  EXPECT_NEAR(path.right_bound[2].x, 2.0, eps);
  EXPECT_NEAR(path.right_bound[2].y, -1.0, eps);

  // add some curvature
  path.points[1].point.pose.position.y = 0.5;

  autoware::behavior_path_planner::drivable_area_expansion::expand_drivable_area(
    path, std::make_shared<autoware::behavior_path_planner::PlannerData>(planner_data));
  // expanded left bound
  for (const auto & p : path.left_bound) {
    EXPECT_GT(p.y, 1.0);
  }
  // Clockwise/right turn: only the outer (left) bound is expanded.
  for (const auto & p : path.right_bound) {
    EXPECT_NEAR(p.y, -1.0, eps);
  }
}

TEST(DrivableAreaExpansion, ExpandsOuterBoundOnlyForRightTurns)
{
  using autoware::behavior_path_planner::drivable_area_expansion::Expansion;
  using autoware::behavior_path_planner::drivable_area_expansion::calculate_expansion_distances;

  const auto calculate = [](const double curvature) {
    Expansion expansion;
    expansion.left_bound_indexes = {0U};
    expansion.right_bound_indexes = {0U};
    expansion.left_projections.resize(1U);
    expansion.right_projections.resize(1U);
    expansion.left_projections.front().distance = 0.75;
    expansion.right_projections.front().distance = 0.75;
    expansion.min_lane_widths = {2.0};
    expansion.curvatures = {curvature};
    calculate_expansion_distances(expansion, {1.0, 1.0}, {1.0, 1.0});
    return expansion;
  };

  const auto right_turn = calculate(-0.1);
  EXPECT_DOUBLE_EQ(right_turn.left_distances.at(0), 0.5);
  EXPECT_DOUBLE_EQ(right_turn.right_distances.at(0), 0.0);

  const auto left_turn = calculate(0.1);
  EXPECT_DOUBLE_EQ(left_turn.left_distances.at(0), 0.25);
  EXPECT_DOUBLE_EQ(left_turn.right_distances.at(0), 0.25);
}

TEST(DrivableAreaExpansion, WideBusKeepsClearanceThroughStraightTurnExit)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<geometry_msgs::msg::Pose> poses(3);
  std::vector<geometry_msgs::msg::Point> left(2), right(2);
  for (size_t i = 0; i < poses.size(); ++i) poses[i].position.x = i * 5.0;
  left[0].y = left[1].y = 1.75;
  right[0].y = right[1].y = -1.75;
  left[1].x = right[1].x = 10.0;
  DrivableAreaExpansionParameters params;
  params.vehicle_info.vehicle_width_m = 4.04;
  params.vehicle_info.wheel_base_m = 5.63;
  params.vehicle_info.front_overhang_m = 1.68;
  params.extra_width = 0.6;
  auto expanded = calculate_expansion(poses, left, right, {0.0, 1e-8, -1e-8}, params);
  for (const auto width : expanded.min_lane_widths) EXPECT_NEAR(width, 4.64, 1e-5);
  // A real curb on the right must shift all extra space toward the inner lane.
  calculate_expansion_distances(expanded, {2.0, 2.0}, {0.0, 0.0});
  EXPECT_NEAR(expanded.left_distances[0], 1.14, 1e-5);
  EXPECT_DOUBLE_EQ(expanded.right_distances[0], 0.0);
  // If both sides are blocked, do not fabricate space beyond those limits.
  calculate_expansion_distances(expanded, {0.0, 0.0}, {0.0, 0.0});
  EXPECT_DOUBLE_EQ(expanded.left_distances[0], 0.0);
  EXPECT_DOUBLE_EQ(expanded.right_distances[0], 0.0);
  // Preserve the previous straight-road behavior for a car that fits its lane.
  params.vehicle_info.vehicle_width_m = 2.0;
  const auto car = calculate_expansion(poses, left, right, {0.0, 0.0, 0.0}, params);
  for (const auto width : car.min_lane_widths) EXPECT_DOUBLE_EQ(width, 0.0);
}

TEST(DrivableAreaExpansion, LateralConnectorDoesNotPinItsInternalEndpoint)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Point> bound(4);
  bound[0].x = 0.0; bound[0].y = 5.25;
  bound[1].x = 10.0; bound[1].y = 5.25;
  bound[2].x = 10.0; bound[2].y = 1.75;
  bound[3].x = 20.0; bound[3].y = 1.75;
  std::vector<Pose> path(2);
  path[1].position.x = 30.0;
  SegmentRtree protected_lines;
  protected_lines.insert(Segment2d{Point2d{0.0, 5.25}, Point2d{10.0, 5.25}});
  DrivableAreaExpansionParameters params;
  params.avoid_linestring_dist = 0.1;
  params.max_expansion_distance = 3.5;
  const auto limits = calculate_maximum_distance(bound, protected_lines, {}, params, LEFT, path);
  EXPECT_DOUBLE_EQ(limits[0], 0.0);
  EXPECT_DOUBLE_EQ(limits[1], 0.0);
  EXPECT_NEAR(limits[2], 3.4, 1e-6);
  // A curved approach changes the projection direction. A small tilt must not
  // recreate the pinned endpoint while the true road edge remains protected.
  auto tilted_path = path;
  tilted_path[1].position.y = 3.0;
  const auto tilted =
    calculate_maximum_distance(bound, protected_lines, {}, params, LEFT, tilted_path);
  EXPECT_DOUBLE_EQ(tilted[1], 0.0);
  EXPECT_NEAR(tilted[2], 3.4, 1e-6);
  // A protected line in the middle of the connector still blocks expansion.
  protected_lines.insert(Segment2d{Point2d{9.0, 3.0}, Point2d{11.0, 3.0}});
  const auto blocked = calculate_maximum_distance(bound, protected_lines, {}, params, LEFT, path);
  EXPECT_LE(blocked[2], 1.15 + 1e-6);
  // No relaxation for a normal longitudinal road boundary.
  std::vector<Point> straight(2);
  straight[0].y = straight[1].y = 5.25;
  straight[1].x = 10.0;
  const auto fixed = calculate_maximum_distance(straight, protected_lines, {}, params, LEFT, path);
  EXPECT_DOUBLE_EQ(fixed[0], 0.0);
  EXPECT_DOUBLE_EQ(fixed[1], 0.0);
}

TEST(VerifiedStraightMargin, RequiresProofAndKeepsObjectsOtherLevelsAndGapsProtected)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  lanelet::LaneletMap map;
  lanelet::Point3d a(9001, 0.0, -1.75, 0.0), b(9002, 20.0, -1.75, 0.0);
  lanelet::LineString3d edge(9003, {a, b});
  edge.attributes()["type"] = "road_border";
  map.add(edge);
  Point p; p.x = 10.0; p.y = -1.75;
  auto check = [&](const std::vector<Polygon2d> & objects,
                   const double height = 0.0) {
    auto point = p; point.z = height;
    std::vector<Point> bound{point};
    apply_verified_straight_margins(bound, map, objects);
    return bound.front().y;
  };
  EXPECT_DOUBLE_EQ(check({}), -1.75);  // No blanket road-border override.
  edge.attributes()["bus:margin_source"] = "carla_paved_straight_v1";
  edge.attributes()["bus:outward_sign"] = "-1";
  a.attributes()["bus:margin:9003"] = "0.65";
  b.attributes()["bus:margin:9003"] = "0.65";
  EXPECT_NEAR(check({}), -2.4, 1e-9);
  EXPECT_DOUBLE_EQ(check({}, 10.0), -1.75);  // Different road level.
  Polygon2d object;
  object.outer() = {{9.0, -2.5}, {9.0, -2.0}, {11.0, -2.0}, {11.0, -2.5}, {9.0, -2.5}};
  EXPECT_DOUBLE_EQ(check({object}), -1.75);
  b.attributes()["bus:margin:9003"] = "0";
  EXPECT_DOUBLE_EQ(check({}), -1.75);  // No interpolation across unverified gaps.
}

TEST(VerifiedStraightMargin, SolidDividerCannotBecomeBodyRoomForEitherTrafficDirection)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  lanelet::LaneletMap map;
  lanelet::Point3d a(9101, 0.0, 0.0, 0.0), b(9102, 20.0, 0.0, 0.0);
  a.attributes()["bus:margin:9103"] = "0.5";
  b.attributes()["bus:margin:9103"] = "0.5";
  lanelet::LineString3d edge(9103, {a, b});
  edge.attributes()["type"] = "line_thin";
  edge.attributes()["subtype"] = "solid";
  edge.attributes()["lane_change"] = "no";
  edge.attributes()["carla:bus_boundary_source"] = "native_nonjunction_edges_v1";
  edge.attributes()["bus:margin_source"] = "carla_paved_straight_v2";
  edge.attributes()["bus:outward_sign"] = "0";
  map.add(edge);
  Point p; p.x = 10.0;
  Pose pose; pose.position.x = 10.0; pose.position.y = -1.75;
  std::vector<Point> right_side{p};
  apply_verified_straight_margins(right_side, map, {}, {pose});
  EXPECT_DOUBLE_EQ(right_side.front().y, 0.0);
  pose.position.y = 1.75;
  std::vector<Point> left_side{p};
  apply_verified_straight_margins(left_side, map, {}, {pose});
  EXPECT_DOUBLE_EQ(left_side.front().y, 0.0);
  Polygon2d approaching_vehicle;
  approaching_vehicle.outer() = {{9.,-0.6},{9.,-0.2},{11.,-0.2},{11.,-0.6},{9.,-0.6}};
  std::vector<Point> blocked{p};
  apply_verified_straight_margins(blocked, map, {approaching_vehicle}, {pose});
  EXPECT_DOUBLE_EQ(blocked.front().y, 0.0);
  std::vector<Point> no_route{p};
  apply_verified_straight_margins(no_route, map, {});
  EXPECT_DOUBLE_EQ(no_route.front().y, 0.0);
  std::vector<Pose> short_route(2,pose);
  short_route[0].position.x = 0.0; short_route[1].position.x = 2.0;
  std::vector<Point> beyond_goal{p};
  apply_verified_straight_margins(beyond_goal, map, {}, short_route);
  EXPECT_DOUBLE_EQ(beyond_goal.front().y, 0.0);
  std::vector<Point> blocked_overhang{p};
  apply_verified_straight_margins(blocked_overhang, map, {approaching_vehicle}, short_route);
  EXPECT_DOUBLE_EQ(blocked_overhang.front().y, 0.0);
  for (auto & reference : short_route) reference.position.y = 10.0;
  std::vector<Point> unrelated_lane{p};
  apply_verified_straight_margins(unrelated_lane, map, {}, short_route);
  EXPECT_DOUBLE_EQ(unrelated_lane.front().y, 0.0);
  EXPECT_EQ(edge.attributeOr("lane_change", std::string{}), "no");
  // Current v3 annotations must obey the same solid-line rule. A claimed
  // outward sign must not turn a painted divider into a measured road edge.
  edge.attributes()["bus:margin_source"] = "carla_paved_body_margin_v3";
  edge.attributes()["bus:paved_boundary_kind"] = "painted_divider";
  for (const auto & sign : {"0", "1", "-1"}) {
    edge.attributes()["bus:outward_sign"] = sign;
    std::vector<Point> current_annotation{p};
    apply_verified_straight_margins(current_annotation, map, {}, {pose});
    EXPECT_DOUBLE_EQ(current_annotation.front().y, 0.0);
  }
  edge.attributes()["type"] = "curbstone";
  std::vector<Point> physical_divider{p};
  apply_verified_straight_margins(physical_divider, map, {}, {pose});
  EXPECT_DOUBLE_EQ(physical_divider.front().y, 0.0);
}

TEST(VerifiedStraightMargin, CurvedRoadEdgeUsesVerifiedStripWithoutMovingLaneReference)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  lanelet::LaneletMap map;
  lanelet::Point3d a(9201,0.,0.,0.), b(9202,10.,2.,0.);
  lanelet::LineString3d edge(9203,{a,b});
  edge.attributes()["type"]="line_thin";edge.attributes()["subtype"]="solid";
  edge.attributes()["bus:margin_source"]="carla_paved_body_margin_v3";
  edge.attributes()["bus:paved_boundary_kind"]="road_edge";
  edge.attributes()["bus:outward_sign"]="1";
  a.attributes()["bus:margin:9203"]="1.2";b.attributes()["bus:margin:9203"]="1.2";
  map.add(edge);
  Point p;p.x=5.;p.y=1.;std::vector<Point> bound{p};
  apply_verified_straight_margins(bound,map,{});
  EXPECT_NEAR(bound[0].x,5.-1.2*2./std::sqrt(104.),1e-9);
  EXPECT_NEAR(bound[0].y,1.+1.2*10./std::sqrt(104.),1e-9);
  EXPECT_DOUBLE_EQ(a.x(),0.);EXPECT_DOUBLE_EQ(b.y(),2.);
  b.attributes()["bus:margin:9203"]="1.21";bound={p};
  apply_verified_straight_margins(bound,map,{});
  EXPECT_DOUBLE_EQ(bound[0].y,1.);
}


TEST(DrivableAreaExpansion, ConnectorWidthAllocationKeepsPhysicalEdgeAndOpensInternalVertex)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  Expansion expansion;
  expansion.min_lane_widths = {5.44};
  expansion.curvatures = {0.0};
  expansion.left_bound_indexes = {0};
  expansion.right_bound_indexes = {1};
  expansion.left_projections.resize(1);
  expansion.right_projections.resize(1);
  expansion.left_projections[0].distance = 1.75;
  expansion.right_projections[0].distance = 1.75;
  // Centre divider is fixed; right boundary joins a fixed road edge to an
  // internal dashed line with 3.4 m of measured clearance to that edge.
  calculate_expansion_distances(expansion, {0.0, 0.0}, {0.0, 0.0, 3.4, 3.4});
  EXPECT_DOUBLE_EQ(expansion.right_distances[1], 0.0);
  EXPECT_NEAR(expansion.right_distances[2], 1.94, 1e-6);
  EXPECT_DOUBLE_EQ(expansion.left_distances[0], 0.0);
  // An object or protected line may close that space on the next update.
  calculate_expansion_distances(expansion, {0.0, 0.0}, {0.0, 0.0, 0.0, 0.0});
  for (const auto distance : expansion.right_distances) EXPECT_DOUBLE_EQ(distance, 0.0);
}

TEST(DrivableAreaExpansion, SharedVertexKeepsLargerSweptWidthRequest)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  Expansion expansion;
  expansion.min_lane_widths = {5.44, 4.04};
  expansion.curvatures = {0.0, 0.0};
  expansion.left_bound_indexes = {0, 0};
  expansion.right_bound_indexes = {0, 0};
  expansion.left_projections.resize(2);
  expansion.right_projections.resize(2);
  for (auto & p : expansion.left_projections) p.distance = 1.75;
  for (auto & p : expansion.right_projections) p.distance = 1.75;
  calculate_expansion_distances(expansion, {0.0, 0.0}, {3.4, 3.4});
  EXPECT_NEAR(expansion.right_distances[0], 1.94, 1e-6);
  EXPECT_NEAR(expansion.right_distances[1], 1.94, 1e-6);
}

TEST(DrivableAreaExpansion, RangeSmoothingIncludesNeighboursAndHonoursDistance)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Point> bound(5);
  for (size_t i = 0; i < bound.size(); ++i) bound[i].x = i;
  Expansion expansion;
  expansion.left_distances = {0.0, 0.0, 2.0, 0.0, 0.0};
  apply_arc_length_range_smoothing(expansion, bound, 1.0, LEFT);
  EXPECT_EQ(expansion.left_distances, (std::vector<double>{0.0, 2.0, 2.0, 2.0, 0.0}));
  expansion.left_distances = {0.0, 2.0, 0.0, 0.0, 0.0};
  apply_arc_length_range_smoothing(expansion, bound, 1.0, LEFT);
  EXPECT_EQ(expansion.left_distances, (std::vector<double>{2.0, 2.0, 2.0, 0.0, 0.0}));
}

TEST(DrivableAreaExpansion, BothWideLaneBoundsReceiveClearanceWithoutSweptWidthRequest)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 20.0;
  for (const auto side : {-1.0, 1.0}) {
    std::vector<Point> bound(21);
    for (size_t i = 0; i < bound.size(); ++i) {
      bound[i].x = i;
      bound[i].y = side * 3.5;
    }
    std::vector<double> distances(bound.size(), 0.0), limits(bound.size(), 3.0);
    smooth_expansion_with_limits(distances, bound, poses, limits, 0.15, 1.0);
    for (const auto distance : distances) EXPECT_NEAR(distance, 1.0, eps);
    expand_bound(bound, poses, distances);
    for (const auto & point : bound) EXPECT_NEAR(point.y, side * 4.5, eps);
  }
}

TEST(DrivableAreaExpansion, SmoothsAbsoluteBoundaryNotOnlyAddedOffset)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 20.0;
  std::vector<Point> bound(21);
  for (size_t i = 0; i < bound.size(); ++i) {
    bound[i].x = i;
    bound[i].y = i == 10 ? 1.75 : 3.5;
  }
  const auto original = bound;
  std::vector<double> distances(bound.size(), 0.0), limits(bound.size(), 3.0);
  smooth_expansion_with_limits(distances, bound, poses, limits, 0.15, 1.0);
  expand_bound(bound, poses, distances);
  ASSERT_EQ(bound.size(), original.size());
  EXPECT_GT(bound[10].y, 4.0);
  for (size_t i = 1; i < bound.size(); ++i) {
    const auto ds = std::hypot(original[i].x-original[i-1].x, original[i].y-original[i-1].y);
    EXPECT_LE(std::abs(bound[i].y-bound[i-1].y), 0.15*ds+eps);
    EXPECT_GE(bound[i].y, original[i].y);
  }
}

TEST(DrivableAreaExpansion, TightPhysicalLimitCreatesGradualTaperInsteadOfClippedNotch)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 20.0;
  std::vector<Point> bound(21);
  for (size_t i = 0; i < bound.size(); ++i) {
    bound[i].x = i;
    bound[i].y = 2.0;
  }
  std::vector<double> distances(bound.size(), 2.0), limits(bound.size(), 3.0);
  limits[10] = 0.0;
  smooth_expansion_with_limits(distances, bound, poses, limits, 0.15, 1.0);
  EXPECT_DOUBLE_EQ(distances[10], 0.0);
  for (size_t i = 0; i < distances.size(); ++i) {
    EXPECT_GE(distances[i], 0.0);
    EXPECT_LE(distances[i], limits[i]);
    if (i > 0) {
      EXPECT_LE(std::abs(distances[i] - distances[i - 1]), 0.15 + eps);
    }
  }
}

TEST(DrivableAreaExpansion, FullyBlockedSidesAreNotExpanded)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 10.0;
  std::vector<Point> bound(2);
  bound[0].y = bound[1].y = 2.0;
  bound[1].x = 10.0;
  std::vector<double> distances{3.0, 3.0};
  smooth_expansion_with_limits(distances, bound, poses, {0.0, 0.0}, 0.15, 1.0);
  EXPECT_EQ(distances, (std::vector<double>{0.0, 0.0}));
}

TEST(DrivableAreaExpansion, BoundOnPathRemainsFinite)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 10.0;
  std::vector<Point> bound(2);
  bound[1].x = 10.0;
  expand_bound(bound, poses, {1.0, 1.0});
  for (const auto & point : bound) {
    EXPECT_TRUE(std::isfinite(point.x));
    EXPECT_DOUBLE_EQ(point.y, 0.0);
  }
}

TEST(DrivableAreaExpansion, EndpointOverhangIsNotTreatedAsLateralWidth)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 10.0;
  std::vector<Point> bound(4);
  const std::vector<double> xs{-10.0, 0.0, 10.0, 20.0};
  for (size_t i = 0; i < bound.size(); ++i) {
    bound[i].x = xs[i];
    bound[i].y = 2.0;
  }
  std::vector<double> distances(bound.size(), 0.0), limits(bound.size(), 3.0);
  smooth_expansion_with_limits(distances, bound, poses, limits, 0.15, 1.0);
  expand_bound(bound, poses, distances);
  ASSERT_EQ(bound.size(), xs.size());
  for (size_t i = 0; i < bound.size(); ++i) {
    EXPECT_NEAR(distances[i], 1.0, eps);
    EXPECT_NEAR(bound[i].x, xs[i], eps);
    EXPECT_NEAR(bound[i].y, 3.0, eps);
  }
}

TEST(VerifiedStraightMargin, DynamicClearanceCannotExpandBeyondProvenPavement)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  auto map = std::make_shared<lanelet::LaneletMap>();
  PathWithLaneId path;
  for (int side : {-1, 1}) {
    const auto id = side < 0 ? 9500 : 9600;
    lanelet::Points3d points;
    for (int i = 0; i < 3; ++i) {
      lanelet::Point3d point(id+i+1, i*10.0, side*1.75, 0.0);
      point.attributes()["bus:margin:"+std::to_string(id)] = "0.45";
      points.push_back(point);
      Point bound;
      bound.x = point.x(); bound.y = point.y();
      (side > 0 ? path.left_bound : path.right_bound).push_back(bound);
    }
    lanelet::LineString3d edge(id, points);
    edge.attributes()["type"] = "road_border";
    edge.attributes()["bus:margin_source"] = "carla_paved_straight_v2";
    edge.attributes()["bus:outward_sign"] = std::to_string(side);
    map->add(edge);
  }
  for (int i = 0; i < 3; ++i) {
    PathPointWithLaneId point;
    point.point.pose.position.x = i*10.0;
    point.point.pose.orientation.w = 1.0;
    path.points.push_back(point);
  }
  auto data = std::make_shared<autoware::behavior_path_planner::PlannerData>();
  data->route_handler = std::make_shared<autoware::route_handler::RouteHandler>(
    autoware::experimental::lanelet2_utils::to_autoware_map_msgs(map));
  data->self_odometry = std::make_shared<nav_msgs::msg::Odometry>();
  data->dynamic_object = std::make_shared<PredictedObjects>();
  auto & params = data->drivable_area_expansion_parameters;
  params.enabled = true;
  params.max_expansion_distance = 3.5;
  params.extra_width = 2.0;
  params.resample_interval = 1.0;
  params.min_bound_interval = 0.5;
  params.curvature_average_window = 5;
  params.max_bound_rate = 0.15;
  params.arc_length_range = 20.0;
  params.avoid_linestring_dist = 0.1;
  params.avoid_linestring_types.emplace_back("road_border");
  params.vehicle_info.vehicle_width_m = 4.04;
  params.vehicle_info.wheel_base_m = 5.63;
  expand_drivable_area(path, data);
  for (const auto & point : path.left_bound) EXPECT_NEAR(point.y, 2.2, eps);
  for (const auto & point : path.right_bound) EXPECT_NEAR(point.y, -2.2, eps);
}

TEST(DrivableAreaExpansion, RestoresLaneAreaLostByCornerShortcutOnEitherSide)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 10.0;
  for (const auto side : {-1.0, 1.0}) {
    std::vector<Point> original(3), expanded(3);
    for (size_t i = 0; i < 3; ++i) {
      original[i].x = expanded[i].x = i * 5.0;
      original[i].y = side * (i == 1 ? 4.0 : 2.0);
      expanded[i].y = side * 3.0;
    }
    preserve_lane_envelope(expanded, original, poses);
    // The raw lane corner must survive, together with widened endpoints.
    bool found_corner = false, found_margin = false;
    for (const auto & p : expanded) {
      if (std::abs(p.x - 5.0) < 1e-6 && std::abs(p.y - side * 4.0) < 1e-6) {
        found_corner = true;
      }
      if (std::abs(p.x) < 1e-6 && std::abs(p.y - side * 3.0) < 1e-6) {
        found_margin = true;
      }
      EXPECT_GE(side * p.y, 2.0 - 1e-6);
    }
    EXPECT_TRUE(found_corner);
    EXPECT_TRUE(found_margin);
  }
}

TEST(DrivableAreaExpansion, InvalidExpandedEnvelopeFallsBackToOriginalLane)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 10.0;
  std::vector<Point> original(2), expanded(4);
  original[0].y = original[1].y = 2.0;
  original[1].x = 10.0;
  expanded[0].y = 3.0;
  expanded[1].x = 10.0; expanded[1].y = 3.0;
  expanded[2].x = 2.0; expanded[2].y = 1.0;
  expanded[3].x = 8.0; expanded[3].y = 4.0;
  preserve_lane_envelope(expanded, original, poses);
  ASSERT_EQ(expanded.size(), original.size());
  EXPECT_EQ(expanded, original);
}

TEST(DrivableAreaExpansion, VerifiedMarginDoesNotFoldBackAcrossGoalOverhang)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 10.0;
  for (const double side : {-1.0, 1.0}) {
    std::vector<Point> original(2), expanded(2);
    original[0].x = expanded[0].x = -3.0;
    original[1].x = expanded[1].x = 20.0;
    original[0].y = original[1].y = side * 1.75;
    expanded[0].y = expanded[1].y = side * 2.95;
    const auto measured = expanded;
    preserve_lane_envelope(expanded, original, poses);
    // Every lateral segment remains at the proven physical edge. The original
    // painted boundary must not be reinserted as a spur under the front axle.
    EXPECT_EQ(expanded, measured);
  }
}

TEST(DrivableAreaExpansion, OffsetEndpointCapsDoNotBecomeBackwardBoundarySpurs)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Pose> poses(2);
  poses[1].position.x = 10.0;
  for (const double side : {-1.0, 1.0}) {
    std::vector<Point> original(2), expanded(2);
    original[0].x = -3.0; original[1].x = 20.0;
    // Curved edge normals change longitudinal coordinates slightly. The old
    // goal cap consequently folded backwards several metres into the body.
    expanded[0].x = -2.95; expanded[1].x = 19.95;
    original[0].y = original[1].y = side * 1.75;
    expanded[0].y = expanded[1].y = side * 2.95;
    preserve_lane_envelope(expanded, original, poses);
    ASSERT_GE(expanded.size(), 2U);
    for (size_t i = 1; i < expanded.size(); ++i) {
      EXPECT_GE(expanded[i].x, expanded[i-1].x - 1e-9);
    }
    LineString2d boundary;
    for (const auto & point : expanded) boundary.emplace_back(point.x,point.y);
    // A centred bus front side at goal+7.3 m must retain the proven clearance.
    EXPECT_GT(boost::geometry::distance(Point2d{17.3,side*2.1},boundary),0.5);
  }
}

TEST(DrivableAreaExpansion, S06EnvelopeNeverClosesBoundaryAcrossGoal)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  std::vector<Point> original;
  for (const auto & xy : std::vector<std::pair<double, double>>{
    {29.8320121765, -75.2170181274},
    {29.8324108124, -74.2170181274},
    {29.8328113556, -73.2170181274},
    {29.8332099915, -72.2170181274},
    {29.8336105347, -71.2170181274},
    {29.8340091705, -70.2170181274},
    {29.8344097137, -69.2170181274},
    {29.8348083496, -68.2170181274},
    {29.8352088928, -67.2170181274},
    {29.8356075287, -66.2170181274},
    {29.8360080719, -65.2170181274},
    {29.8364067078, -64.2170181274},
    {29.836807251, -63.2170181274},
    {29.8372058868, -62.2170181274},
    {29.8376064301, -61.2170181274},
    {29.8380050659, -60.2170181274},
    {29.8384056091, -59.2170181274},
    {29.838804245, -58.2170181274},
    {29.8392028809, -57.2170181274},
    {29.8396034241, -56.2170181274},
    {29.8400020599, -55.2170181274},
    {29.8404026031, -54.2170181274},
    {29.840801239, -53.2170181274},
    {29.8412017822, -52.2170181274},
    {29.8416004181, -51.2170181274},
    {29.8420009613, -50.2170181274},
    {29.8423995972, -49.2170181274},
    {29.8428001404, -48.2170181274},
    {29.8431987762, -47.2170181274},
    {29.8435993195, -46.2170181274},
    {29.8439979553, -45.2170181274},
    {29.8443984985, -44.2170181274},
    {29.8447971344, -43.2170181274},
    {29.8451976776, -42.2170219421},
    {29.8455963135, -41.2170219421},
    {29.8459949493, -40.2170219421},
    {29.8463954926, -39.2170219421},
    {29.8467941284, -38.2170219421},
    {29.8471946716, -37.2170219421},
    {29.8475933075, -36.2170219421},
    {29.8479938507, -35.2170219421},
    {29.8483924866, -34.2170219421},
    {29.8487930298, -33.2170219421},
    {29.8491916656, -32.2170219421},
    {29.8495922089, -31.2170219421},
    {29.8499908447, -30.2170219421},
    {29.8500118256, -30.1653289795},
    {29.8504123688, -29.1653289795},
    {29.8508110046, -28.1653289795},
    {29.8512115479, -27.1653289795},
    {29.8516101837, -26.1653289795},
    {29.8520107269, -25.1653289795},
    {29.8524093628, -24.1653289795},
    {29.852809906, -23.1653289795},
    {29.8532085419, -22.1653289795},
    {29.8536090851, -21.1653289795},
    {29.8540077209, -20.1653289795},
    {29.8544063568, -19.1653289795},
    {29.8548069, -18.1653308868},
    {29.8551330566, -17.1653308868},
    {29.8540039062, -16.1653308868},
    {29.8508605957, -15.1653366089},
    {29.8457336426, -14.1653490067},
    {29.8386230469, -13.1653747559},
    {29.8298492432, -12.1654176712},
    {29.7796287537, -11.1670017242},
    {29.6416549683, -10.1768922806},
    {29.4169597626, -9.20279598236},
    {29.1072883606, -8.25229454041},
    {28.7150497437, -7.33278369904},
    {28.2432994843, -6.45141887665},
    {27.6957092285, -5.61506080627},
    {27.0765380859, -4.83021783829},
    {26.3906059265, -4.10299777985},
    {25.6443462372, -3.43779039383},
    {24.8447189331, -2.83778691292},
    {23.9974117279, -2.30724143982},
    {23.1084403992, -1.84992325306},
    {22.1841220856, -1.46907711029},
    {21.2310199738, -1.16741085052},
    {20.2559013367, -0.947065353394},
    {19.2656936646, -0.80960559845},
    {18.2674274445, -0.756007313728},
    {17.2669811249, -0.757292985916},
    {17.1800327301, -0.75750464201},
    {16.1800365448, -0.759938657284},
    {15.1800394058, -0.762372732162},
    {14.1800422668, -0.7648067474369999},
    {13.1800451279, -0.767240822315},
    {12.1800489426, -0.769674837589},
    {11.1800508499, -0.772108912468},
    {10.1800546646, -0.774542927742},
    {9.18005752563, -0.776977002621},
    {8.180060386659999, -0.779411017895},
    {7.18006229401, -0.781845092773},
    {6.18006515503, -0.784279108047},
    {5.18006801605, -0.786713182926},
    {4.18007087708, -0.7891471982},
    {3.18007421494, -0.7915812730789999},
    {2.18007802963, -0.7940152883529999},
    {1.18008089066, -0.7964493036269999},
    {0.1800827384, -0.798883378506},
    {-0.8199134469030001, -0.80131739378},
    {-1.8199095726, -0.803751468658},
    {-2.81990766525, -0.806185483932},
    {-3.81990385056, -0.808619558811},
    {-4.81990242004, -0.811053574085},
    {-5.81989860535, -0.8134876489640001},
    {-6.819896698, -0.8159216642380001},
    {-7.8198928833, -0.818355739117},
    {-8.819890022279999, -0.820789754391},
    {-9.81988620758, -0.823223829269},
    {-10.8198843002, -0.825657844543},
    {-11.8198804855, -0.828091859818},
    {-12.8198766708, -0.830525934696},
    {-13.8198747635, -0.83295994997},
    {-14.8198709488, -0.835394024849},
    {-15.8198671341, -0.8378280401230001},
    {-16.8198680878, -0.840262115002},
    {-17.8198642731, -0.842696130276},
    {-18.8198604584, -0.8451302051539999},
    {-19.8198566437, -0.8475642204279999},
    {-20.819852829, -0.849998295307},
    {-21.819852829, -0.852432310581},
    {-22.8198490143, -0.85486638546},
    {-23.8198451996, -0.857300400734},
    {-24.8198413849, -0.859734416008},
    {-25.8198413849, -0.862168490887},
    {-26.8198375702, -0.864602506161},
    {-27.8198337555, -0.8670365810390001},
    {-28.8198299408, -0.8694705963130001},
    {-29.8198299408, -0.871904671192},
    {-30.8198261261, -0.874338686466},
    {-31.8198223114, -0.876772761345},
    {-32.8198165894, -0.879206776619},
    {-33.8198165894, -0.881640851498},
    {-34.8198165894, -0.884074866772},
    {-35.81980896, -0.88650894165},
    {-36.3798065186, -0.887871980667},
    {-37.3798027039, -0.890693664551},
    {-38.3779983521, -0.94516658783},
    {-39.3675880432, -1.08683109283},
    {-40.3409767151, -1.31460011005},
    {-41.2906799316, -1.6267234087},
    {-42.2094078064, -2.02080368996},
    {-43.0901031494, -2.49381303787},
    {-43.925994873, -3.04211854935},
    {-44.7106704712, -3.66150903702},
    {-45.4380989075, -4.34722661972},
    {-46.103931427, -5.09294033051},
    {-46.7059936523, -5.89103555679},
    {-47.2402687073, -6.73601007462},
    {-47.7031326294, -7.62212181091},
    {-48.0914306641, -8.54334640503},
    {-48.4025344849, -9.493425369260001},
    {-48.6343231201, -10.4659004211},
    {-48.7852210999, -11.4541625977},
    {-48.8542060852, -12.4514961243},
    {-48.8484687805, -13.4518356323},
    {-48.8451538086, -13.6258440018},
    {-48.826385498, -14.6256694794},
    {-48.8094482422, -15.6255254745},
    {-48.7945251465, -16.6254138947},
    {-48.7815551758, -17.6253299713},
    {-48.7706298828, -18.6252689362},
    {-48.7616882324, -19.6252288818},
    {-48.7547302246, -20.6252040863},
    {-48.749786377, -21.6251926422},
    {-48.7468566895, -22.6251888275},
    {-48.7459106445, -23.6251888275},
    {-48.7469787598, -24.6251869202},
    {-48.7500305176, -25.6251831055},
    {-48.7550964355, -26.625169754},
    {-48.7616386414, -27.6251487732},
    {-48.7682571411, -28.625125885},
    {-48.7748794556, -29.6251049042},
    {-48.7814979553, -30.625082016},
    {-48.7881202698, -31.6250610352},
    {-48.7947387695, -32.625038147},
    {-48.8013572693, -33.6250152588},
    {-48.8079795837, -34.6249961853},
    {-48.8099975586, -34.9300003052},
    {-48.8166160583, -35.929977417},
    {-48.8232383728, -36.9299545288},
    {-48.8298568726, -37.9299354553},
    {-48.836479187, -38.9299125671},
    {-48.8430976868, -39.929889679},
    {-48.8497161865, -40.9298706055},
    {-48.856338501, -41.9298477173},
    {-48.8629570007, -42.9298248291},
    {-48.8695793152, -43.9298019409},
    {-48.8761978149, -44.9297790527},
    {-48.8828201294, -45.9297599792},
    {-48.8894386292, -46.9297370911},
    {-48.8960571289, -47.9297142029},
    {-48.9026794434, -48.9296951294},
    {-48.9092979431, -49.9296722412},
    {-48.9159202576, -50.929649353},
    {-48.9225387573, -51.9296264648},
    {-48.9291572571, -52.9296035767},
    {-48.9357795715, -53.9295845032},
    {-48.9423980713, -54.929561615},
    {-48.9490203857, -55.9295425415},
    {-48.9556388855, -56.9295196533},
    {-48.9622612, -57.9294967651},
    {-48.9688796997, -58.929473877},
    {-48.9754981995, -59.9294509888},
    {-48.9821205139, -60.9294281006},
    {-48.9887390137, -61.9294090271},
    {-48.9953613281, -62.9293861389},
    {-49.0019798279, -63.9293670654},
    {-49.0085983276, -64.92934417719999},
    {-49.0152206421, -65.9293212891},
    {-49.0218391418, -66.9292984009},
    {-49.0284614563, -67.9292755127},
    {-49.0350799561, -68.9292602539},
    {-49.0417022705, -69.9292297363},
    {-49.0483207703, -70.9292144775},
    {-49.05493927, -71.92918396},
    {-49.0615615845, -72.9291687012},
    {-49.0681800842, -73.92914581300001},
  }) {
    Point p; p.x = xy.first; p.y = xy.second;
    original.push_back(p);
  }
  std::vector<Point> expanded;
  for (const auto & xy : std::vector<std::pair<double, double>>{
    {29.8320121765, -75.2170181274},
    {29.7924108156087, -74.21700210567329},
    {29.75281136195642, -73.21698623653053},
    {29.71321000112609, -72.21697006221986},
    {29.67361054753479, -71.21695404049314},
    {29.63400918654348, -70.21693801876643},
    {29.59440973276927, -69.2169224547916},
    {29.55480837206088, -68.216905975313},
    {29.51520891822569, -67.21689056392214},
    {29.47560755757827, -66.21687393185957},
    {29.43600810368211, -65.21685867305267},
    {29.39640674309566, -64.21684188840614},
    {29.35680728950436, -63.21682586667942},
    {29.33720592690873, -62.21681785576607},
    {29.33760647020873, -61.21681785576607},
    {29.33800510600871, -60.21681785581607},
    {29.33840564882764, -59.21681880946584},
    {29.33880428472764, -58.21681880946584},
    {29.33920292100871, -57.21681785581607},
    {29.33960346420871, -56.21681785581607},
    {29.34000210000871, -55.21681785581607},
    {29.34040264282764, -54.21681880946584},
    {29.34080127910871, -53.21681785581607},
    {29.34120182192764, -52.21681880946584},
    {29.34160045820871, -51.21681785581607},
    {29.34200100102764, -50.21681880946584},
    {29.34239963730871, -49.21681785581607},
    {29.34280018050871, -48.21681785581607},
    {29.34319881630873, -47.21681785576607},
    {29.34359935960873, -46.21681785576607},
    {29.34399799540871, -45.21681785581607},
    {29.34439853822764, -44.21681880946584},
    {29.34479717450902, -43.21681785505209},
    {29.36312971590285, -42.21682977250423},
    {29.40352834862464, -41.21684571793896},
    {29.44392698155287, -40.21686089646937},
    {29.48432752164418, -39.21687691820009},
    {29.52472615423546, -38.21689293996301},
    {29.56512669401179, -37.21690949967789},
    {29.60552532691807, -36.21692498341644},
    {29.64592586675537, -35.21694139054735},
    {29.68632449960068, -34.21695702686987},
    {29.72672503959198, -33.21697304859658},
    {29.76712367218328, -32.21698907031509},
    {29.80752421227459, -31.21700509204581},
    {29.84792284486431, -30.21702111772123},
    {29.37001186410436, -30.16513671877942},
    {29.41041240409567, -29.16515274050614},
    {29.45081103668698, -28.16516876219285},
    {29.49121157677828, -27.16518478392357},
    {29.53161020936957, -26.16520080568628},
    {29.57201074914748, -25.16521736145687},
    {29.61240938205218, -24.16523284913971},
    {29.65280992189106, -23.16524925232633},
    {29.69320855473478, -22.16526489259314},
    {29.73360909472609, -21.16528091431985},
    {29.77400772725642, -20.16529708863053},
    {29.81440635997821, -19.16531303406527},
    {29.8548069, -18.1653308868},
    {29.8551330566, -17.1653308868},
    {29.8540039062, -16.1653308868},
    {29.8508605957, -15.1653366089},
    {29.8457336426, -14.1653490067},
    {29.8386230469, -13.1653747559},
    {29.8298492432, -12.1654176712},
    {29.59898249155034, -11.18856133875561},
    {29.33164275517483, -10.21389135128641},
    {28.97918529749035, -9.320746646350482},
    {28.57467540462586, -8.395797775098089},
    {28.04256860134791, -7.659272350929244},
    {27.50162039333184, -6.944158507351514},
    {26.82354520912145, -6.194489001095819},
    {26.19927232109256, -5.640473225799179},
    {25.41088087603281, -5.007886050045967},
    {24.89285156044965, -4.375265126672193},
    {24.33367262426862, -3.72244275116089},
    {23.54358424712353, -3.092847604046375},
    {22.82305725561756, -2.531289791210735},
    {21.95891315207927, -2.006774710321204},
    {21.14308634801938, -1.602376514165705},
    {20.19317335395314, -1.257350735151321},
    {19.24832069206623, -0.9973639315759308},
    {18.2674274445, -0.756007313728},
    {17.2669811249, -0.757292985916},
    {17.1800327301, -0.75750464201},
    {16.18013390778525, -0.7999385387894383},
    {15.1802341317705, -0.8423724951728765},
    {14.18033434860343, -0.8848063919707239},
    {13.18043457067583, -0.9272403483590617},
    {12.18053574606979, -0.9696742451440771},
    {11.18063501406375, -1.012108201534092},
    {10.1807361894577, -1.054542098319108},
    {9.180836410438864, -1.096976054710931},
    {8.180936632069972, -1.139409951496173},
    {7.18103592293401, -1.181843907829643},
    {6.181136147868221, -1.22427780460682},
    {5.181236343263298, -1.266711761060897},
    {4.181287884593853, -1.289145717090518},
    {3.181291252836491, -1.291579791895564},
    {2.181295038304461, -1.294013807240693},
    {1.181297898173852, -1.296447822517517},
    {0.1812997470744694, -1.298881897393693},
    {-0.8186964382285307, -1.301315912667693},
    {-1.818692534051139, -1.303749987472977},
    {-2.818690658896779, -1.306184002825342},
    {-3.81868681208319, -1.308618077626152},
    {-4.818685414267081, -1.311052092979755},
    {-5.81868156687319, -1.313486167779152},
    {-6.818679691646779, -1.315920183131343},
    {-7.818675844823177, -1.318354257932152},
    {-8.818672983803678, -1.320788273206153},
    {-9.818669201226742, -1.323222348162342},
    {-10.81866729384674, -1.325656363436342},
    {-11.81866347682503, -1.328090378705691},
    {-12.81865966444684, -1.330524453589343},
    {-13.81865775714684, -1.332958468863343},
    {-14.81865391032318, -1.335392543664152},
    {-15.81865012542553, -1.337826559010693},
    {-16.81865105512646, -1.340260633831278},
    {-17.81864726442553, -1.342694649163693},
    {-18.81864344972553, -1.345128724041692},
    {-19.81863963502553, -1.347562739315693},
    {-20.81863579052318, -1.349996814122152},
    {-21.81863582496802, -1.352430829479992},
    {-22.81863197582318, -1.354864904275152},
    {-23.81862819092553, -1.357298919621693},
    {-24.81862437622553, -1.359732934895693},
    {-25.81862435106579, -1.362167009713452},
    {-26.81862056152553, -1.364601025048693},
    {-27.81861674682553, -1.367035099926693},
    {-28.81861293212553, -1.369469115200693},
    {-29.81861290696579, -1.371903190018452},
    {-30.81860911742553, -1.374337205353693},
    {-31.81860527292318, -1.376771280160152},
    {-32.81859957840432, -1.379205295501043},
    {-33.81859955556578, -1.381639370324452},
    {-34.81859958536802, -1.384073385670992},
    {-35.81859191688104, -1.386507460453853},
    {-36.36438672068238, -1.347612679171152},
    {-37.36438290598238, -1.350434363055152},
    {-38.32209871367879, -1.574644143829111},
    {-39.30316338026724, -1.812307688284947},
    {-40.12659522819596, -2.174550792803807},
    {-40.86379265564872, -2.547492028599458},
    {-41.70729044455962, -3.103838805633202},
    {-42.366151967962, -3.636821834082674},
    {-43.13033992873754, -4.298336680295877},
    {-43.67259186411407, -4.839877441003307},
    {-44.37779310234968, -5.24527241943716},
    {-45.13811895962639, -5.910953233416236},
    {-45.76814192785199, -6.468075963699914},
    {-46.41970431497171, -7.240886057146545},
    {-46.96826317777586, -7.955122490853944},
    {-47.51733186840926, -8.803495046258039},
    {-47.90435127669492, -9.615167676870787},
    {-48.27457992132002, -10.50676354758455},
    {-48.5363278231108, -11.48243431342689},
    {-48.78020052612635, -12.45375230649932},
    {-48.8484687805, -13.4518356323},
    {-48.8451538086, -13.6258440018},
    {-48.826385498, -14.6256694794},
    {-48.8094482422, -15.6255254745},
    {-48.7945251465, -16.6254138947},
    {-48.7815551758, -17.6253299713},
    {-48.7706298828, -18.6252689362},
    {-48.7616882324, -19.6252288818},
    {-48.7547302246, -20.6252040863},
    {-48.749786377, -21.6251926422},
    {-48.7468566895, -22.6251888275},
    {-48.7459106445, -23.6251888275},
    {-48.7469787598, -24.6251869202},
    {-48.7500305176, -25.6251831055},
    {-48.7550964355, -26.625169754},
    {-48.7616386414, -27.6251487732},
    {-48.7682571411, -28.625125885},
    {-48.73488033170209, -29.62536964444895},
    {-48.70149970750417, -30.62561149649789},
    {-48.66812289810625, -31.62585525594684},
    {-48.63474227390835, -32.62609710799578},
    {-48.60136165482785, -33.62633971789973},
    {-48.30799052693838, -34.62830422378535},
    {-48.31000850987609, -34.93330955831183},
    {-48.31662700957609, -35.93328667011183},
    {-48.32324932399287, -36.93326376933833},
    {-48.32986783650327, -37.93324661568008},
    {-48.33649013827642, -38.93322182026149},
    {-48.34310863799254, -39.93319891948833},
    {-48.3497271504036, -40.93318176593009},
    {-48.35634945227609, -41.93315697041183},
    {-48.36296795197609, -42.93313408221183},
    {-48.36959026647609, -43.93311119401183},
    {-48.37620877871996, -44.93309020049931},
    {-48.38283108067642, -45.9330692323615},
    {-48.38944958047609, -46.93304634421183},
    {-48.39606809271995, -47.93302535069932},
    {-48.40269039467609, -48.93300438251183},
    {-48.40930889437609, -49.93298149431183},
    {-48.41593120887609, -50.93295860611183},
    {-48.42254970857642, -51.9329357179615},
    {-48.42916820837642, -52.9329128298615},
    {-48.43579053531963, -53.93289565094931},
    {-48.44240903511962, -54.93287276274931},
    {-48.44903134951963, -55.93285368924931},
    {-48.45564983677642, -56.93282890646182},
    {-48.4622721639036, -57.93280792553008},
    {-48.46889065097642, -58.93278313016183},
    {-48.47550915077642, -59.93276024196183},
    {-48.48213146509287, -60.93273734113833},
    {-48.48874997760327, -61.93272018748009},
    {-48.49537227929287, -62.93269537943833},
    {-48.50199077917609, -63.93267631851183},
    {-48.5086092915036, -64.93265533762974},
    {-48.51523159337609, -65.93263054221184},
    {-48.52185009307609, -66.93260765401183},
    {-48.52847240740932, -67.93258474061493},
    {-48.53509092017057, -68.93257143954192},
    {-48.54171322160931, -69.93253896421494},
    {-48.54833172140932, -70.93252370541494},
    {-48.55495023373631, -71.93249509516865},
    {-48.56157253577609, -72.93247795431184},
    {-48.56819103547609, -73.93245506611184},
    {-49.06818008001058, -73.92914518002766},
    {-49.0681800842, -73.92914581300001},
    {-50.81814193724894, -73.9175605774},
  }) {
    Point p; p.x = xy.first; p.y = xy.second;
    expanded.push_back(p);
  }
  std::vector<Pose> poses;
  for (const auto & xy : std::vector<std::pair<double, double>>{
    {35.0820121765, -75.2191162109},
    {35.0828107171171, -73.21911637031678},
    {35.08360925858091, -71.21911652973391},
    {35.08440773356098, -69.21911668912449},
    {35.08520622362445, -67.21911684852108},
    {35.08600519213306, -65.21911700810877},
    {35.08680464057243, -63.21911716788823},
    {35.08760410289768, -61.21911732767323},
    {35.08840349450349, -59.21911748742998},
    {35.08920288609625, -57.21911764718671},
    {35.09000227978109, -55.21911780694428},
    {35.09080167093424, -53.21911796670085},
    {35.09160111957517, -51.21911812648038},
    {35.09130948088885, -50.21911805205108},
    {35.08686969486484, -49.2191158392813},
    {35.07375425933685, -48.19849365470587},
    {35.04895273630225, -47.21909970303671},
    {35.00717927512302, -46.21908278192808},
    {34.94466502648277, -45.21905773918058},
    {34.85726188873059, -44.21902285458578},
    {34.80012522812447, -43.69494779213611},
    {34.74099458653599, -43.2189763098817},
    {34.59586307252788, -42.21891827326996},
    {34.42584266973158, -41.21885038083625},
    {34.2350815560028, -40.21877427503911},
    {34.04420061420119, -39.29530517348321},
    {34.02183342385513, -39.19120107965139},
    {33.80792988787442, -38.21860375884597},
    {33.6087211436996, -37.34330340971258},
    {33.57983562179482, -37.21851262089935},
    {33.34759324809428, -36.21841978719493},
    {33.15640643754071, -35.39512220006379},
    {33.1153509038958, -35.21832691840702},
    {32.9934701071518, -34.68735422431935},
    {32.88725673532569, -34.21823577955505},
    {32.7164383352663, -33.44413708512302},
    {32.66745892807815, -33.21814787314478},
    {32.46010559621182, -32.21806488753852},
    {32.31837991692041, -31.48422142604182},
    {32.26934484049134, -31.2179885084781},
    {32.09390144925314, -30.1835584082994},
    {31.99383197527627, -29.51086956659908},
    {31.9541934836631, -29.21786233880549},
    {31.83792634495665, -28.21781580027346},
    {31.77387116512216, -27.52316886539362},
    {31.7505233769951, -27.21778080334184},
    {31.68800930247944, -26.21775575029017},
    {31.6740319026449, -25.92968936944316},
    {31.65734664392027, -25.52669004782651},
    {31.64623599143696, -25.21773898149302},
    {31.62105527506071, -24.21772884192829},
    {31.61100859565931, -23.52727111166778},
    {31.60831900336944, -23.21772367407876},
    {31.60387902813348, -22.21772181986079},
    {31.60347064452485, -21.67595991788248},
    {31.60350486353655, -21.52729398021915},
    {31.60418590089559, -19.52729409730035},
    {31.60501316379045, -17.52729425788813},
    {31.60084376524442, -15.52730378823994},
    {31.59059300165102, -13.52732269825583},
    {31.58870315555, -13.16860198975},
    {31.51496252836663, -11.53099765504855},
    {31.27749409360393, -9.541268895855829},
    {30.75965518884289, -7.619307273299573},
    {29.87480156716071, -5.796740483060638},
    {28.76720848988604, -4.129574751848473},
    {27.40062934741049, -2.649975708046837},
    {25.8434615501682, -1.401725201191164},
    {24.09542010860706, -0.3919199325451596},
    {22.24290366782885, 0.3839869190626271},
    {20.28612439530963, 0.7795737680170433},
    {18.29380842294058, 0.9639195176319827},
    {17.17577362060001, 0.9924902021900002},
    {16.29531944066631, 0.9903471207599154},
    {14.29532536532991, 0.985478997314082},
    {12.29533128994527, 0.9806108917736966},
    {10.29533721451187, 0.9757428088579605},
    {8.295343139082929, 0.9708747241073272},
    {6.295349063680954, 0.9660066282785778},
    {4.295354988302359, 0.9611385228444701},
    {2.295360912891141, 0.9562704308132245},
    {0.2953668374143454, 0.9514023657242493},
    {-1.704627238055137, 0.9465342976304532},
    {-3.704621313444297, 0.9416661965369031},
    {-5.704615388788953, 0.9367980771591079},
    {-7.704609464146423, 0.9319299630465588},
    {-9.704603539501861, 0.9270618480983083},
    {-11.7045976149138, 0.9221937563656875},
    {-13.70459169046467, 0.9173257217083558},
    {-15.70458576605256, 0.9124577022589677},
    {-17.7045798414908, 0.9075896213317102},
    {-19.70457391680253, 0.9027214884266563},
    {-21.70456799217711, 0.8978533813421646},
    {-23.7045620676952, 0.8929853332155602},
    {-25.70455614322871, 0.8881172914277411},
    {-27.70455021866482, 0.8832492096209845},
    {-29.70454429404716, 0.8783811057212982},
    {-31.70453836943322, 0.8735130034318906},
    {-33.70453244480566, 0.8686448959946665},
    {-35.8240680695, 0.8634858131399999},
    {-37.7022180721364, 0.8004922744042469},
    {-39.69701856226847, 0.6233475532650572},
    {-41.62508850196658, 0.1426891750382786},
    {-43.46832705160395, -0.7118741391079235},
    {-45.1594506033689, -1.782986537642833},
    {-46.66945203320017, -3.11321584087117},
    {-47.96165782760662, -4.638898947110901},
    {-49.01682726697959, -6.353843804439194},
    {-49.84815791406069, -8.188433141739262},
    {-50.32167113853941, -10.12610248551834},
    {-50.54781981288853, -12.11702815639116},
    {-50.5948352814, -13.6591935158},
    {-50.58846521106794, -14.11395380940739},
    {-50.55307804210783, -16.11365575968668},
    {-50.52705075001808, -18.11349431660445},
    {-50.50948058972588, -20.11342892516016},
    {-50.49841736120169, -22.11338957934709},
    {-50.49635283611011, -24.1133963818263},
    {-50.50239680399388, -26.11338968044384},
    {-50.51514697090061, -28.11334913033778},
    {-50.52815360346649, -30.11330676340397},
    {-50.54138946139802, -32.11326296353832},
    {-50.55463009549562, -34.11321913440112},
    {-50.55794143675, -34.6134109497},
    {-50.56786992535685, -36.11317530912166},
    {-50.58110970132358, -38.11313148631931},
    {-50.59434961584928, -40.11308766240159},
    {-50.60758971576963, -42.11304383685994},
    {-50.62082986490789, -44.11300001099248},
    {-50.63406996587914, -46.11295618544388},
    {-50.64731006139741, -48.11291235993136},
    {-50.66055016267867, -50.11286853438071},
    {-50.67379027056449, -52.11282470878633},
    {-50.68703037976898, -54.11278088318322},
    {-50.70027048876707, -56.11273705758148},
    {-50.71351059721154, -58.1126932319834},
    {-50.72675069525665, -60.11264940645417},
    {-50.73999077327768, -62.1126055810575},
    {-50.75323089448098, -64.11256175537495},
    {-50.76647113646062, -66.11251792889284},
    {-50.77971139697208, -68.11247410228805},
    {-50.79295149996335, -70.11243027672606},
    {-50.8061914659341, -72.11238645207118},
    {-50.81814193725, -73.9175605774},
  }) {
    Pose p; p.position.x = xy.first; p.position.y = xy.second;
    poses.push_back(p);
  }
  preserve_lane_envelope(expanded, original, poses);
  LineString2d center;
  for (const auto & p : poses) center.push_back({p.position.x, p.position.y});
  ASSERT_GE(expanded.size(), 2U);
  for (const auto & p : expanded) {
    EXPECT_GT(point_to_linestring_projection({p.x, p.y}, center).distance, 0.5);
  }
}

TEST(DrivableAreaExpansion, RouteHandoffRetainsVerifiedMarginAtSharedGoalEndpoint)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  const auto file = std::filesystem::path(__FILE__).parent_path().parent_path() /
    "test_data/s04_handoff_envelope.csv";
  std::ifstream input(file);
  ASSERT_TRUE(input.good());
  std::vector<Point> original, expanded;
  std::vector<Pose> poses;
  std::string row;
  while (std::getline(input, row)) {
    if (row.empty() || row.front() == '#') continue;
    std::replace(row.begin(), row.end(), ',', ' ');
    std::istringstream stream(row);
    char kind;
    Point p;
    ASSERT_TRUE(static_cast<bool>(stream >> kind >> p.x >> p.y >> p.z));
    if (kind == 'O') original.push_back(p);
    else if (kind == 'E') expanded.push_back(p);
    else if (kind == 'P') { Pose pose; pose.position = p; poses.push_back(pose); }
    else FAIL() << "Unexpected fixture row";
  }
  ASSERT_EQ(original.size(), 121U);
  ASSERT_EQ(expanded.size(), 121U);
  ASSERT_EQ(poses.size(), 62U);
  preserve_lane_envelope(expanded, original, poses);
  // This shared-goal overlay used to discard every verified margin, moving
  // the near-ego boundary into the physical body by half a metre on reroute.
  const auto nearest = std::min_element(expanded.begin(), expanded.end(),
    [](const auto & a, const auto & b) {
      return std::hypot(a.x + 126.16, a.y - 40.87) <
             std::hypot(b.x + 126.16, b.y - 40.87);
    });
  ASSERT_NE(nearest, expanded.end());
  EXPECT_NEAR(nearest->x, -126.1573375846149, 1e-8);
  EXPECT_NEAR(nearest->y, 40.87247085882188, 1e-8);
  // Independent Shapely oracle: close both half-corridors at their overhang
  // extents, not diagonally at the rear-axle start/goal. No published road
  // boundary or physical clearance tolerance is changed by these test caps.
  Pose cap_start, cap_end;
  cap_start.position.x = -128.1977985404603; cap_start.position.y = 71.38721806402953;
  cap_end.position.x = -75.47274965542411; cap_end.position.y = -2.7330312076189633;
  poses.insert(poses.begin(),cap_start); poses.push_back(cap_end);
  Polygon2d area;
  for (const auto & p : expanded) area.outer().push_back({p.x, p.y});
  for (auto i = poses.rbegin(); i != poses.rend(); ++i) {
    area.outer().push_back({i->position.x, i->position.y});
  }
  boost::geometry::correct(area);
  EXPECT_TRUE(boost::geometry::is_valid(area));
  EXPECT_NEAR(boost::geometry::area(area), 267.2317911432067, 1e-6);
}

static void checkRecordedUnionFixture(
  const std::string & filename, const double expected_area,
  const double start_x, const double start_y, const double end_x, const double end_y)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  const auto file = std::filesystem::path(__FILE__).parent_path().parent_path() /
    ("test_data/" + filename);
  std::ifstream input(file);
  ASSERT_TRUE(input.good());
  std::vector<Point> original, expanded;
  std::vector<Pose> poses;
  std::string row;
  while (std::getline(input, row)) {
    if (row.empty() || row.front() == '#') continue;
    std::replace(row.begin(), row.end(), ',', ' ');
    std::istringstream stream(row);
    char kind;
    Point point;
    ASSERT_TRUE(static_cast<bool>(stream >> kind >> point.x >> point.y >> point.z));
    if (kind == 'O') original.push_back(point);
    else if (kind == 'E') expanded.push_back(point);
    else if (kind == 'P') { Pose pose; pose.position = point; poses.push_back(pose); }
    else FAIL() << "Unexpected fixture row";
  }
  preserve_lane_envelope(expanded, original, poses);
  const auto nearest = std::min_element(expanded.begin(), expanded.end(),
    [](const auto & a, const auto & b) { return std::abs(a.x + 100.0) < std::abs(b.x + 100.0); });
  ASSERT_NE(nearest, expanded.end());
  EXPECT_NEAR(nearest->y, -0.5421187191410026, 1e-8);
  // Independent GEOS union of the recorded valid inputs. A syntactically
  // valid Boost result used to lose 52.6 m² of the expanded half corridor.
  Pose cap_start, cap_end;
  cap_start.position.x = start_x; cap_start.position.y = start_y;
  cap_end.position.x = end_x; cap_end.position.y = end_y;
  poses.insert(poses.begin(), cap_start); poses.push_back(cap_end);
  Polygon2d area;
  for (const auto & point : expanded) area.outer().push_back({point.x, point.y});
  for (auto i = poses.rbegin(); i != poses.rend(); ++i) {
    area.outer().push_back({i->position.x, i->position.y});
  }
  boost::geometry::correct(area);
  EXPECT_TRUE(boost::geometry::is_valid(area));
  EXPECT_NEAR(boost::geometry::area(area), expected_area, 1e-6);
}

TEST(DrivableAreaExpansion, ValidUnionMustRetainTheExpandedHalfCorridor)
{
  checkRecordedUnionFixture("s03_verified_union.csv", 776.793775544759,
    -127.82125431737869, 7.0414331120988285, 35.45240811209411, 168.91785620702794);
}

TEST(DrivableAreaExpansion, AreaSummationRoundoffDoesNotDiscardVerifiedStrip)
{
  checkRecordedUnionFixture("s03_verified_union_roundoff.csv", 799.0388719988603,
    -128.4978096411991, 11.06592301088628, 35.608624337183855, 174.7585374548391);
}

TEST(DrivableAreaExpansion, SharedEndpointUsesExactPublishedCoordinateBeforeValidation)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  const auto file = std::filesystem::path(__FILE__).parent_path().parent_path() /
    "test_data/junction_260m_envelope.csv";
  std::ifstream input(file);
  ASSERT_TRUE(input.good());
  std::vector<Point> original, expanded;
  std::vector<Pose> poses;
  std::string row;
  while (std::getline(input, row)) {
    if (row.empty() || row.front() == '#') continue;
    std::replace(row.begin(), row.end(), ',', ' ');
    std::istringstream stream(row);
    char kind; Point p;
    ASSERT_TRUE(static_cast<bool>(stream >> kind >> p.x >> p.y >> p.z));
    if (kind == 'O') original.push_back(p);
    else if (kind == 'E') expanded.push_back(p);
    else if (kind == 'P') { Pose pose; pose.position = p; poses.push_back(pose); }
    else FAIL() << "Unexpected fixture row";
  }
  // Shared overhang caps from an independent Shapely union of this fixture.
  auto verification_spine = poses;
  Pose cap_start, cap_end;
  cap_start.position.x = -73.83288847222096; cap_start.position.y = -2.7290398019055746;
  cap_end.position.x = -10.043939444060468; cap_end.position.y = 200.43598559292153;
  verification_spine.insert(verification_spine.begin(),cap_start);
  verification_spine.push_back(cap_end);
  const auto polygon = [&](const std::vector<Point> & bound) {
    Polygon2d area;
    for (const auto & p : bound) area.outer().emplace_back(p.x, p.y);
    for (auto i = verification_spine.rbegin(); i != verification_spine.rend(); ++i)
      area.outer().emplace_back(i->position.x, i->position.y);
    boost::geometry::correct(area);
    return area;
  };
  const auto original_area = polygon(original);
  const auto expanded_area = polygon(expanded);
  ASSERT_TRUE(boost::geometry::is_valid(original_area));
  ASSERT_TRUE(boost::geometry::is_valid(expanded_area));
  preserve_lane_envelope(expanded, original, poses);
  const auto actual = polygon(expanded);
  ASSERT_TRUE(boost::geometry::is_valid(actual));
  // The bus's right rear corner was rejected when the whole 2.54 m verified
  // expansion was discarded because of a duplicate point 30 m behind ego.
  EXPECT_TRUE(boost::geometry::covered_by(Point2d{-45.80140612845213, -4.656484326797941}, actual));
  EXPECT_FALSE(boost::geometry::covered_by(Point2d{-43.0, -8.0}, actual));
  // Independent overlay implementations differ by 1.98e-7 m^2 on this
  // 1758 m^2 fixture. Allow one square millimetre for that numeric comparison;
  // runtime polygon validity and physical margins are unchanged.
  constexpr double numeric_area_tolerance = 1e-6;
  // Reference area from an independent union of the recorded valid inputs.
  EXPECT_NEAR(boost::geometry::area(actual), 1803.0234089864646, numeric_area_tolerance);
  std::vector<Polygon2d> lost_original, lost_expanded, added;
  boost::geometry::difference(original_area, actual, lost_original);
  boost::geometry::difference(expanded_area, actual, lost_expanded);
  boost::geometry::difference(actual, original_area, added);
  const auto area_sum = [](const std::vector<Polygon2d> & polygons) {
    double sum = 0.0;
    for (const auto & p : polygons) sum += std::abs(boost::geometry::area(p));
    return sum;
  };
  EXPECT_LT(area_sum(lost_original), numeric_area_tolerance);
  EXPECT_LT(area_sum(lost_expanded), numeric_area_tolerance);
  for (const auto & p : added) {
    std::vector<Polygon2d> unproven;
    boost::geometry::difference(p, expanded_area, unproven);
    EXPECT_LT(area_sum(unproven), numeric_area_tolerance);
  }
}

TEST(DrivableAreaExpansion, RecordedCapBacktracksDoNotCancelDistantExpansion)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  for (const auto * filename : {"ring_start_cap_backtrack.csv", "ring_end_cap_backtrack.csv",
                                "s05_double_cap_crossing.csv"}) {
    SCOPED_TRACE(filename);
    const auto file = std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / filename;
    std::ifstream stream(file);
    ASSERT_TRUE(stream.good());
    std::vector<Point> original, expanded;
    std::vector<Pose> poses;
    std::string line;
    while (std::getline(stream, line)) {
      if (line.empty() || line.front() == '#') continue;
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream row(line);
      char kind; Point p;
      row >> kind >> p.x >> p.y >> p.z;
      ASSERT_FALSE(row.fail());
      if (kind == 'O') original.push_back(p);
      else if (kind == 'E') expanded.push_back(p);
      else if (kind == 'P') { Pose pose; pose.position = p; poses.push_back(pose); }
    }
    const auto lateral_at = [](const std::vector<Point> & bound, double y) {
      for (size_t i=1; i<bound.size(); ++i) {
        const auto & a=bound[i-1]; const auto & b=bound[i];
        if ((a.y-y)*(b.y-y) <= 0.0 && a.y != b.y)
          return a.x + (b.x-a.x)*(y-a.y)/(b.y-a.y);
      }
      return std::numeric_limits<double>::quiet_NaN();
    };
    const double proposed = lateral_at(expanded, 100.0);
    ASSERT_GT(std::abs(proposed-lateral_at(original,100.0)),1.19);
    preserve_lane_envelope(expanded, original, poses);
    EXPECT_NEAR(lateral_at(expanded,100.0),proposed,1e-6);
    if (std::string(filename) == "s05_double_cap_crossing.csv") {
      // Both bounds overhang the recorded centerline. Close both half polygons
      // at the shared overhang caps measured independently from the fixture.
      Pose start, end;
      start.position.x = 36.38269712563232; start.position.y = 72.79347563373514;
      end.position.x = 39.138314662018644; end.position.y = 175.82177236281012;
      poses.insert(poses.begin(), start);
      poses.push_back(end);
    }
    const auto half = [&](const std::vector<Point> & bound) {
      Polygon2d p;
      for (const auto & q : bound) p.outer().emplace_back(q.x,q.y);
      for (auto it=poses.rbegin();it!=poses.rend();++it)
        p.outer().emplace_back(it->position.x,it->position.y);
      boost::geometry::correct(p); return p;
    };
    const auto result=half(expanded), before=half(original);
    ASSERT_TRUE(boost::geometry::is_valid(result));
    std::vector<Polygon2d> lost;
    boost::geometry::difference(before,result,lost);
    double loss=0.; for (const auto & p : lost) loss += std::abs(boost::geometry::area(p));
    EXPECT_LT(loss,1e-6);
  }
}

TEST(DrivableAreaExpansion, AdjacentQueueUsesExistingObjectMarginOnlyOnItsOwnDeck)
{
  using namespace autoware::behavior_path_planner::drivable_area_expansion;
  DrivableAreaExpansionParameters params;
  params.object_exclusion.exclude_static = true;
  params.object_exclusion.left_offset = params.object_exclusion.right_offset = 0.75;
  params.vehicle_info.max_lateral_offset_m = 2.1;
  params.vehicle_info.min_lateral_offset_m = -1.95;
  params.vehicle_info.max_height_offset_m = 4.25;

  PathWithLaneId original;
  for (int x = 0; x <= 60; x += 2) {
    PathPointWithLaneId point;
    point.point.pose.orientation.w = 1.;
    point.point.pose.position.x = x;
    point.point.pose.position.z = 10.;
    original.points.push_back(point);
    auto edge = point.point.pose.position;
    edge.y = 5.;
    original.left_bound.push_back(edge);
    edge.y = -5.;
    original.right_bound.push_back(edge);
  }
  PredictedObjects objects;
  auto & car = objects.objects.emplace_back();
  auto & label = car.classification.emplace_back();
  label.label = label.CAR;
  car.shape.type = car.shape.BOUNDING_BOX;
  car.shape.dimensions.x = 4.8;
  car.shape.dimensions.y = 2.16;
  car.shape.dimensions.z = 1.5;
  auto & pose = car.kinematics.initial_pose_with_covariance.pose;
  pose.orientation.w = 1.;
  pose.position.x = 40.;
  pose.position.y = 3.5;
  for (double height : {0.75, 10.75}) {
    pose.position.z = height;
    auto path = original;
    clip_stationary_adjacent_vehicles(path, objects, params);
    EXPECT_EQ(path.right_bound, original.right_bound);
    const auto inner = std::min_element(path.left_bound.begin(), path.left_bound.end(),
      [](const auto & a, const auto & b) {return a.y < b.y;});
    EXPECT_NEAR(inner->y, height < 1. ? 5. : 3.5 - 1.08 - 0.75, 1e-8);
  }

  lanelet::LaneletMap map;
  const auto line = [](int id, double a, double b, double c, double d) {
    return lanelet::LineString3d(id, {lanelet::Point3d(id+1,a,b,10.),lanelet::Point3d(id+2,c,d,10.)});
  };
  lanelet::Lanelet lane(1, line(10,0.,1.75,44.,1.75), line(20,0.,-1.75,44.,-1.75));
  lane.addRegulatoryElement(lanelet::TrafficLight::make(
    2, {}, {line(30,44.,-1.,44.,1.)}, line(40,44.,-6.,44.,6.)));
  map.add(lane);
  for (auto & point : original.points) point.lane_ids.push_back(1);
  const auto check = [&](double x, double y, double speed, double angle, double expected) {
    auto path = original;
    pose.position.x = x;
    pose.position.y = y;
    pose.orientation.w = std::cos(angle/2.);
    pose.orientation.z = std::sin(angle/2.);
    car.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
    clip_stationary_adjacent_vehicles(path, objects, params, &map);
    const auto & bound = y > 0 ? path.left_bound : path.right_bound;
    double nearest = 5.;
    for (const auto & pt : bound) nearest = std::min(nearest, std::abs(pt.y));
    EXPECT_NEAR(nearest, expected, 1e-6);
  };
  check(40., 3.6, 0., 0., 5.);
  check(40., -3.5, 0., 0., 5.);
  check(40., -3.2, 0., 0., 1.37);
  check(30., -3.5, 0., 0., 1.67);
  check(40., -3.5, .05, 0., 5.);
  check(40., -3.5, 2., 0., 5.);
  check(40., -3.5, 0., M_PI, 5.);
}
