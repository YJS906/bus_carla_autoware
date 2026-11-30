// Copyright 2026 Autoware contributors
// Licensed under the Apache License, Version 2.0.
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/reference_envelope.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/path_projection.hpp"

#include <autoware_utils/geometry/geometry.hpp>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/area.hpp>
#include <boost/geometry/algorithms/buffer.hpp>
#include <boost/geometry/algorithms/covered_by.hpp>
#include <boost/geometry/algorithms/difference.hpp>
#include <boost/geometry/algorithms/disjoint.hpp>
#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/geometry/algorithms/union.hpp>
#include <boost/geometry/io/wkt/write.hpp>
#include <boost/multiprecision/cpp_int.hpp>
#include <boost/geometry/strategies/strategies.hpp>
#include <boost/geometry/strategies/agnostic/buffer_distance_symmetric.hpp>
#include <boost/geometry/strategies/cartesian/buffer_end_flat.hpp>
#include <boost/geometry/strategies/cartesian/buffer_join_miter.hpp>
#include <boost/geometry/strategies/cartesian/buffer_point_circle.hpp>
#include <boost/geometry/strategies/cartesian/buffer_side_straight.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <iomanip>

namespace autoware::behavior_path_planner::drivable_area_expansion
{
namespace
{
bool no_new_object_overlap_exact(
  const Polygon2d & original, const Polygon2d & published, const Polygon2d & object)
{
  namespace bg = boost::geometry;
  using Exact = boost::multiprecision::cpp_rational;
  using ExactPoint = bg::model::d2::point_xy<Exact>;
  using ExactPolygon = bg::model::polygon<ExactPoint>;
  using ExactMulti = bg::model::multi_polygon<ExactPolygon>;
  const auto convert = [](const Polygon2d & source) {
    ExactPolygon result;
    for (const auto & p : source.outer()) result.outer().emplace_back(Exact(p.x()),Exact(p.y()));
    for (const auto & ring : source.inners()) {
      result.inners().emplace_back();
      for (const auto & p : ring) result.inners().back().emplace_back(Exact(p.x()),Exact(p.y()));
    }
    return result;
  };
  const auto obstacle=convert(object), old_region=convert(original), new_region=convert(published);
  if (!bg::is_valid(obstacle) || !bg::is_valid(old_region) || !bg::is_valid(new_region)) return false;
  ExactMulti before,after,increase;
  bg::intersection(old_region,obstacle,before);
  bg::intersection(new_region,obstacle,after);
  if ((!before.empty() && !bg::is_valid(before)) || (!after.empty() && !bg::is_valid(after))) {
    return false;
  }
  bg::difference(after,before,increase);
  return increase.empty();
}

Polygon2d half_corridor(const std::vector<Point> & bound, const std::vector<Pose> & path)
{
  Polygon2d polygon;
  for (const auto & p : bound) polygon.outer().emplace_back(p.x, p.y);
  for (auto it = path.rbegin(); it != path.rend(); ++it) {
    polygon.outer().emplace_back(it->position.x, it->position.y);
  }
  boost::geometry::correct(polygon);
  return polygon;
}

bool extract_bound(
  const Polygon2d & polygon, const std::vector<Point> & original,
  const std::vector<Pose> & path, std::vector<Point> & output)
{
  const auto & ring = polygon.outer();
  if (ring.size() < 4) return false;
  const size_t n = ring.size() - 1;
  const auto nearest_vertex = [&](const Point & point) {
    size_t nearest = 0;
    for (size_t i = 1; i < n; ++i) {
      if (std::hypot(ring[i].x()-point.x, ring[i].y()-point.y) <
          std::hypot(ring[nearest].x()-point.x, ring[nearest].y()-point.y)) nearest = i;
    }
    return nearest;
  };
  const size_t start = nearest_vertex(path.front().position);
  const size_t finish = nearest_vertex(path.back().position);
  if (start == finish) return false;
  LineString2d centre;
  for (const auto & pose : path) centre.emplace_back(pose.position.x, pose.position.y);
  std::vector<Point> candidates[2];
  double scores[2]{};
  for (size_t direction = 0; direction < 2; ++direction) {
    const size_t step = direction == 0 ? 1 : n-1;
    for (size_t i = (start+step)%n; i != finish; i = (i+step)%n) {
      const double distance = point_to_linestring_projection(ring[i], centre).distance;
      if (distance < 1e-5) continue;
      Point point;
      point.x = ring[i].x(); point.y = ring[i].y();
      const auto closest = std::min_element(original.begin(), original.end(), [&](const auto & a, const auto & b) {
        return autoware_utils::calc_distance2d(a, point) < autoware_utils::calc_distance2d(b, point);
      });
      point.z = closest->z;
      if (candidates[direction].empty() ||
          autoware_utils::calc_distance2d(candidates[direction].back(), point) > 1e-5) {
        candidates[direction].push_back(point);
        scores[direction] += distance;
      }
    }
  }
  output = candidates[scores[0] > scores[1] ? 0 : 1];
  return output.size() >= 2;
}
}  // namespace

std::vector<Pose> reference_divider_with_caps(
  const std::vector<Pose> & path, const std::vector<Point> & left,
  const std::vector<Point> & right)
{
  namespace bg = boost::geometry;
  if (path.size() < 2 || left.size() < 2 || right.size() < 2) return {};
  if (bg::is_valid(half_corridor(left,path)) && bg::is_valid(half_corridor(right,path))) {
    return {};
  }
  Polygon2d whole;
  for (const auto & p : left) whole.outer().emplace_back(p.x,p.y);
  for (auto it=right.rbegin(); it!=right.rend(); ++it) whole.outer().emplace_back(it->x,it->y);
  bg::correct(whole);
  if (!bg::is_valid(whole)) return {};
  auto divider=path;
  auto start=path.front(), finish=path.back();
  start.position.x=(left.front().x+right.front().x)/2.0;
  start.position.y=(left.front().y+right.front().y)/2.0;
  finish.position.x=(left.back().x+right.back().x)/2.0;
  finish.position.y=(left.back().y+right.back().y)/2.0;
  if (autoware_utils::calc_distance2d(start.position,path.front().position)>1e-5) {
    divider.insert(divider.begin(),start);
  }
  if (autoware_utils::calc_distance2d(finish.position,path.back().position)>1e-5) {
    divider.push_back(finish);
  }
  const auto first=half_corridor(left,divider), second=half_corridor(right,divider);
  if (!bg::is_valid(first) || !bg::is_valid(second)) return {};
  MultiPolygon2d united, outside, missing;
  bg::union_(first,second,united);
  if (united.size()!=1 || !bg::is_valid(united)) return {};
  bg::difference(united,whole,outside);
  bg::difference(whole,united,missing);
  if (!outside.empty() || !missing.empty()) return {};
  return divider;
}

bool preserve_free_reference_envelope(
  std::vector<Point> & bound, const std::vector<Point> & road_bound,
  const std::vector<Pose> & path, const MultiPolygon2d & reference_footprints,
  const MultiPolygon2d & object_footprints)
{
  namespace bg = boost::geometry;
  const auto reject = [](const int stage) {
    if (std::getenv("BUS_REFERENCE_ENVELOPE_DEBUG")) {
      std::cerr << "reference envelope rejected at stage " << stage << std::endl;
    }
    return false;
  };
  if (bound.size() < 2 || road_bound.size() < 2 || path.size() < 2 ||
      reference_footprints.empty()) return reject(1);
  const auto original = half_corridor(bound, path);
  const auto road = half_corridor(road_bound, path);
  if (!bg::is_valid(original) || !bg::is_valid(road)) return reject(2);

  MultiPolygon2d envelope;
  for (const auto & footprint : reference_footprints) {
    if (!bg::is_valid(footprint)) return reject(3);
    if (envelope.empty()) envelope.push_back(footprint);
    else {
      MultiPolygon2d merged;
      bg::union_(envelope, footprint, merged);
      if (merged.empty() || !bg::is_valid(merged)) return reject(4);
      envelope = std::move(merged);
    }
  }
  MultiPolygon2d free;
  bg::intersection(envelope, road, free);
  if (free.empty() || !bg::is_valid(free)) return reject(5);
  for (const auto & object : object_footprints) {
    if (!bg::is_valid(object)) return reject(6);
    if (bg::disjoint(free, object)) continue;
    MultiPolygon2d clipped;
    bg::difference(free, object, clipped);
    free = std::move(clipped);
    if (free.empty()) return reject(7);
  }
  if (!bg::is_valid(free)) return reject(8);
  // Overlay intersection vertices can round a few ulps beyond an input edge.
  // Inset proposed additions by ten micrometres, then retain the exact road and
  // object validation below. This adds clearance instead of tolerating an escape.
  MultiPolygon2d inset;
  bg::buffer(
    free, inset, bg::strategy::buffer::distance_symmetric<double>(-1e-5),
    bg::strategy::buffer::side_straight(), bg::strategy::buffer::join_miter(),
    bg::strategy::buffer::end_flat(), bg::strategy::buffer::point_circle(8));
  if (inset.empty() || !bg::is_valid(inset)) return reject(14);
  MultiPolygon2d merged;
  bg::union_(original, inset, merged);
  if (merged.size() > 1 && bg::is_valid(merged)) {
    // A proposed footprint beyond an obstacle may leave an isolated island.
    // It is not reachable from the existing corridor and must not be filled
    // or published. Retain only a component proven to contain the entire
    // original corridor; all downstream road/object checks still apply.
    MultiPolygon2d connected;
    for (const auto & component : merged) {
      MultiPolygon2d missing;
      bg::difference(original, component, missing);
      if (missing.empty()) connected.push_back(component);
    }
    if (connected.size() == 1) merged = std::move(connected);
  }
  // Published left/right boundaries cannot represent disconnected regions or
  // holes. Never fill one to obtain a usable path.
  if (merged.size() != 1 || !merged.front().inners().empty() || !bg::is_valid(merged)) return reject(9);
  std::vector<Point> candidate;
  if (!extract_bound(merged.front(), bound, path, candidate)) return reject(10);
  const auto published = half_corridor(candidate, path);
  if (!bg::is_valid(published)) return reject(11);
  // A shared collinear edge can make covered_by report false even when both
  // overlay differences and their published coordinates preserve the region.
  // Require an empty difference; do not accept a nonzero area tolerance.
  MultiPolygon2d removed;
  bg::difference(original, published, removed);
  if (!removed.empty()) return reject(11);
  MultiPolygon2d added;
  bg::difference(published, original, added);
  for (const auto & polygon : added) {
    if (!bg::covered_by(polygon, road)) {
      if (std::getenv("BUS_REFERENCE_ENVELOPE_DEBUG")) {
        MultiPolygon2d outside;
        bg::difference(polygon, road, outside);
        std::cerr << "added area outside road: " << bg::area(outside) << std::endl;
      }
      return reject(12);
    }
  }
  // Compare occupied regions before and after the union directly. Subtracting
  // the original first creates shared-edge slivers that can make Boost's
  // overlay report the entire obstacle as an intersection. This equivalent
  // ordering requires no new occupied region, with no numeric area tolerance.
  for (const auto & object : object_footprints) {
    if (bg::disjoint(published, object)) continue;
    MultiPolygon2d before_overlap, after_overlap, increase;
    bg::intersection(original, object, before_overlap);
    bg::intersection(published, object, after_overlap);
    bg::difference(after_overlap, before_overlap, increase);
    if (!increase.empty()) {
      // Double overlay can produce different rounded intersection vertices for
      // an unchanged edge (recorded cap fixture: 7e-16 m2). Recompute from the
      // original binary coordinates with exact rational arithmetic. No area
      // tolerance is accepted: any exact increase still rejects the candidate.
      if (no_new_object_overlap_exact(original,published,object)) continue;
      if (std::getenv("BUS_REFERENCE_ENVELOPE_DEBUG")) {
        std::cerr << std::setprecision(17) << "object overlap increase area=" << bg::area(increase)
                  << " before=" << bg::wkt(before_overlap) << " after=" << bg::wkt(after_overlap)
                  << " increase=" << bg::wkt(increase) << '\n';
      }
      return reject(13);
    }
  }
  bound = std::move(candidate);
  return true;
}
}  // namespace autoware::behavior_path_planner::drivable_area_expansion
