// Copyright 2023 TIER IV, Inc.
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

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/map_utils.hpp"

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/parameters.hpp"

#include <boost/geometry/algorithms/distance.hpp>
#include <boost/geometry/strategies/strategies.hpp>

#include <lanelet2_core/Attribute.h>
#include <lanelet2_core/primitives/LineString.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace autoware::behavior_path_planner::drivable_area_expansion
{
SegmentRtree extract_uncrossable_segments(
  const lanelet::LaneletMap & lanelet_map, const Point & ego_point,
  const DrivableAreaExpansionParameters & params)
{
  std::vector<Segment2d> uncrossable_segments_in_range;
  LineString2d line;
  const auto ego_p = Point2d{ego_point.x, ego_point.y};
  const auto linestrings = [&]() {
    if (params.max_path_arc_length <= 0.0) {
      return lanelet::ConstLineStrings3d{
        lanelet_map.lineStringLayer.begin(), lanelet_map.lineStringLayer.end()};
    }
    const auto range = params.max_path_arc_length;
    const lanelet::BoundingBox2d search_area{
      lanelet::BasicPoint2d{ego_point.x - range, ego_point.y - range},
      lanelet::BasicPoint2d{ego_point.x + range, ego_point.y + range}};
    return lanelet_map.lineStringLayer.search(search_area);
  }();

  for (const auto & ls : linestrings) {
    if (has_types(ls, params.avoid_linestring_types)) {
      line.clear();
      for (const auto & p : ls) line.push_back(Point2d{p.x(), p.y()});
      for (auto segment_idx = 0LU; segment_idx + 1 < line.size(); ++segment_idx) {
        Segment2d segment = {line[segment_idx], line[segment_idx + 1]};
        if (
          params.max_path_arc_length <= 0.0 ||
          boost::geometry::distance(segment, ego_p) < params.max_path_arc_length) {
          uncrossable_segments_in_range.push_back(segment);
        }
      }
    }
  }
  // Bulk construction retains every protected segment and avoids repeated
  // R*-tree reinsertion work on each planning cycle.
  return SegmentRtree(uncrossable_segments_in_range.begin(), uncrossable_segments_in_range.end());
}

bool has_types(
  const lanelet::ConstLineString3d & ls,
  const std::vector<DrivableAreaExpansionParameters::LinestringType> & types)
{
  constexpr auto no_type = "";
  const auto type = ls.attributeOr(lanelet::AttributeName::Type, no_type);
  const auto subtype = ls.attributeOr(lanelet::AttributeName::Subtype, no_type);
  const auto matches_type = [&](const auto & t) { return t.matches(type, subtype); };
  return (type != no_type && std::find_if(types.begin(), types.end(), matches_type) != types.end());
}

void apply_verified_straight_margins(
  std::vector<Point> & bound, const lanelet::LaneletMap & map,
  const std::vector<Polygon2d> & objects, [[maybe_unused]] const std::vector<Pose> & path_poses)
{
  if (bound.empty()) return;
  double min_x = bound.front().x, max_x = min_x;
  double min_y = bound.front().y, max_y = min_y;
  for (const auto & p : bound) {
    min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
  }
  const auto lines = map.lineStringLayer.search(lanelet::BoundingBox2d{
    lanelet::BasicPoint2d{min_x - 1.0, min_y - 1.0},
    lanelet::BasicPoint2d{max_x + 1.0, max_y + 1.0}});
  // Map metadata and segment geometry are independent of the boundary point.
  // Resolve them once, retaining the original line/segment order and all proof
  // conditions. Most nearby map lines do not carry a verified roadside margin.
  struct VerifiedSegment
  {
    double ax, ay, az, bz, dx, dy, length, sign, ma, mb;
  };
  std::vector<VerifiedSegment> verified;
  for (const auto & ls : lines) {
    const auto source = ls.attributeOr("bus:margin_source", std::string{});
    const auto type = ls.attributeOr("type", std::string{});
    const auto kind = ls.attributeOr("bus:paved_boundary_kind", std::string{});
    const bool painted_line = type == "line_thin" &&
      ls.attributeOr("subtype", std::string{}) == "solid";
    const bool measured_road_edge = source == "carla_paved_body_margin_v3" &&
      painted_line && kind == "road_edge";
    const bool legacy_shoulder = type == "road_border" &&
      (source == "carla_paved_straight_v1" || source == "carla_paved_straight_v2");
    // A paved strip beyond a solid divider is still a different traffic lane.
    // Legacy margin annotations cannot authorize crossing that divider, even
    // when no current object occupies it. Only measured outside road-edge or
    // shoulder strips may enlarge the envelope here.
    if (!(measured_road_edge || legacy_shoulder)) continue;
    const double sign = ls.attributeOr("bus:outward_sign", 0.0);
    if (std::abs(sign) != 1.0) continue;
    const double maximum = measured_road_edge ? 1.2 : 0.65;
    const auto key = "bus:margin:" + std::to_string(ls.id());
    for (size_t i = 1; i < ls.size(); ++i) {
      const auto & a = ls[i - 1]; const auto & b = ls[i];
      const double dx = b.x() - a.x(), dy = b.y() - a.y();
      const double length = std::hypot(dx, dy);
      if (length < 1e-6) continue;
      const double ma = a.attributeOr(key, 0.0), mb = b.attributeOr(key, 0.0);
      if (ma <= 0.0 || mb <= 0.0 || ma > maximum || mb > maximum) continue;
      verified.push_back({a.x(), a.y(), a.z(), b.z(), dx, dy, length, sign, ma, mb});
    }
  }
  for (auto & p : bound) {
    for (const auto & v : verified) {
      const double t = ((p.x - v.ax) * v.dx + (p.y - v.ay) * v.dy) /
        (v.length * v.length);
      if (t < 0.0 || t > 1.0 ||
          std::hypot(p.x - v.ax - t * v.dx, p.y - v.ay - t * v.dy) > 0.12 ||
          std::abs(p.z - v.az - t * (v.bz - v.az)) > 0.1) continue;
      const double margin = v.ma + t * (v.mb - v.ma);
      const double sign = v.sign;
      Point target = p;
      target.x -= sign * v.dy / v.length * margin;
      target.y += sign * v.dx / v.length * margin;
      const Segment2d swept{{p.x, p.y}, {target.x, target.y}};
      const bool blocked = std::any_of(objects.begin(), objects.end(), [&](const auto & object) {
        return boost::geometry::distance(swept, object) < 0.01;
      });
      if (!blocked) p = target;
      break;
    }
  }
}
}  // namespace autoware::behavior_path_planner::drivable_area_expansion
