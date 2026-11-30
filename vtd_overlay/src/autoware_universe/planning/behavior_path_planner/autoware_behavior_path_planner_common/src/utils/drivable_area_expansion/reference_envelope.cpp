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
#include <boost/geometry/strategies/strategies.hpp>
#include <boost/geometry/strategies/agnostic/buffer_distance_symmetric.hpp>
#include <boost/geometry/strategies/cartesian/buffer_end_flat.hpp>
#include <boost/geometry/strategies/cartesian/buffer_join_miter.hpp>
#include <boost/geometry/strategies/cartesian/buffer_point_circle.hpp>
#include <boost/geometry/strategies/cartesian/buffer_side_straight.hpp>
#include <boost/multiprecision/gmp.hpp>
#include <boost/geometry/geometries/point_xy.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>

namespace autoware::behavior_path_planner::drivable_area_expansion
{
namespace
{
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

namespace
{
// Cache only within one restoration call. Original and object coordinates do
// not change during its conservative inset search; each new candidate resets
// its own exact geometry. No result survives into another planning frame.
class ExactExclusion
{
  using Rational = boost::multiprecision::mpq_rational;
  using ExactPolygon = boost::geometry::model::polygon<
    boost::geometry::model::d2::point_xy<Rational>>;
  using ExactMultiPolygon = boost::geometry::model::multi_polygon<ExactPolygon>;

  static ExactPolygon convert(const Polygon2d & input)
  {
    ExactPolygon output;
    for (const auto & point : input.outer()) {
      output.outer().emplace_back(Rational(point.x()), Rational(point.y()));
    }
    for (const auto & hole : input.inners()) {
      output.inners().emplace_back();
      for (const auto & point : hole) {
        output.inners().back().emplace_back(Rational(point.x()), Rational(point.y()));
      }
    }
    if (!boost::geometry::is_valid(output)) throw std::invalid_argument("Invalid exact polygon");
    return output;
  }

public:
  explicit ExactExclusion(const Polygon2d & original) : original_(original) {}
  void new_candidate() { after_.reset(); }

  bool check(const Polygon2d & published, const Polygon2d & object)
  {
    namespace bg = boost::geometry;
    try {
      if (!before_) before_ = convert(original_);
      if (!after_) after_ = convert(published);
      auto found = objects_.find(&object);
      if (found == objects_.end()) found = objects_.emplace(&object, convert(object)).first;
      // (published intersect object) minus (original intersect object) is the
      // exact newly occupied set. Restrict before differencing long corridors.
      ExactMultiPolygon before_overlap, after_overlap, increase;
      bg::intersection(*before_, found->second, before_overlap);
      bg::intersection(*after_, found->second, after_overlap);
      if (!bg::is_valid(before_overlap) || !bg::is_valid(after_overlap)) return false;
      bg::difference(after_overlap, before_overlap, increase);
      return increase.empty();
    } catch (const std::exception &) {
      return false;
    }
  }

private:
  const Polygon2d & original_;
  std::optional<ExactPolygon> before_, after_;
  std::map<const Polygon2d *, ExactPolygon> objects_;
};
}  // namespace

bool has_no_new_object_overlap_exact(
  const Polygon2d & original, const Polygon2d & published, const Polygon2d & object)
{
  ExactExclusion proof(original);
  return proof.check(published, object);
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
  // A rounded connection to an existing edge can still create a microscopic
  // new occupied wedge. Contract only the proposed free-space addition and
  // rebuild it; every original-road/object/topology check remains mandatory.
  // This is a bounded conservative geometry search, not an overlap tolerance.
  ExactExclusion exact_exclusion(original);
  const auto try_inset = [&](const double inset_distance) {
    MultiPolygon2d inset;
    bg::buffer(
      free, inset, bg::strategy::buffer::distance_symmetric<double>(-inset_distance),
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
    exact_exclusion.new_candidate();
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
      if (!increase.empty() && !exact_exclusion.check(published, object)) {
        return reject(13);
      }
    }
    bound = std::move(candidate);
    return true;
  };
  for (const double inset_distance : {1e-5, 2e-5, 4e-5, 8e-5, 16e-5, 32e-5, 64e-5}) {
    if (try_inset(inset_distance)) return true;
  }
  return false;
}
}  // namespace autoware::behavior_path_planner::drivable_area_expansion
