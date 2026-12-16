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

#include <selfcar/trajectory_safety/surveyed_rail.hpp>
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/drivable_area_expansion.hpp"

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/footprints.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/map_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/parameters.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/path_projection.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/reference_envelope.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/types.hpp"

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"

#include <autoware/interpolation/linear_interpolation.hpp>
#include <autoware/motion_utils/resample/resample.hpp>
#include <autoware/motion_utils/trajectory/interpolation.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/system/stop_watch.hpp>

#include <boost/geometry/strategies/strategies.hpp>
#include <boost/geometry/algorithms/union.hpp>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/convex_hull.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/multiprecision/cpp_int.hpp>
#include <boost/geometry/algorithms/covered_by.hpp>
#include <boost/geometry/geometries/register/point.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace
{
struct InitializedLongDoublePoint
{
  long double x{}, y{};
  InitializedLongDoublePoint() = default;
  InitializedLongDoublePoint(long double x_value, long double y_value)
  : x(x_value), y(y_value) {}
};
}  // namespace

BOOST_GEOMETRY_REGISTER_POINT_2D(
  InitializedLongDoublePoint, long double, boost::geometry::cs::cartesian, x, y)

namespace autoware::behavior_path_planner::drivable_area_expansion
{

namespace
{
constexpr double kTurnCurvatureThreshold = 1.0e-4;

Point2d convert_point(const Point & p)
{
  return Point2d{p.x, p.y};
}

Projection project_bound_on_path(const Point2d & point, const LineString2d & path)
{
  auto projection = point_to_linestring_projection(point, path);
  // Bounds extend past the planned start/goal by the vehicle envelope. Measure
  // lateral distance against the endpoint tangent, not diagonal distance to
  // the endpoint: longitudinal overhang must not become requested corridor width.
  const auto extend_endpoint = [&](const Point2d & end, const Point2d & neighbour) {
    const auto direction = end - neighbour;
    const auto offset = point - end;
    if (boost::geometry::distance(projection.projected_point, end) < 1e-6 &&
        boost::geometry::distance(end, neighbour) > 1e-6 &&
        offset.x() * direction.x() + offset.y() * direction.y() > 0.0) {
      const auto lateral = point_to_line_projection(point, neighbour, end);
      projection.projected_point = lateral.point;
      projection.distance = lateral.distance;
    }
  };
  if (path.size() > 1) {
    extend_endpoint(path.front(), path[1]);
    extend_endpoint(path.back(), path[path.size() - 2]);
  }
  return projection;
}
}  // namespace

void reuse_previous_poses(
  const PathWithLaneId & path, std::vector<Pose> & prev_poses,
  std::vector<double> & prev_curvatures, const Point & ego_point,
  const DrivableAreaExpansionParameters & params)
{
  std::vector<Pose> cropped_poses;
  std::vector<double> cropped_curvatures;
  const auto ego_is_behind =
    prev_poses.size() > 1 &&
    autoware::motion_utils::calcLongitudinalOffsetToSegment(prev_poses, 0, ego_point) < 0.0;
  const auto ego_is_far =
    !prev_poses.empty() && autoware_utils::calc_distance2d(ego_point, prev_poses.front()) < 0.0;
  // make sure the reused points are not behind the current original drivable area
  LineString2d left_bound;
  LineString2d right_bound;
  for (const auto & p : path.left_bound) left_bound.push_back(convert_point(p));
  for (const auto & p : path.right_bound) right_bound.push_back(convert_point(p));
  LineString2d prev_poses_ls;
  for (const auto & p : prev_poses) prev_poses_ls.push_back(convert_point(p.position));
  auto prev_poses_across_bounds = boost::geometry::intersects(left_bound, prev_poses_ls) ||
                                  boost::geometry::intersects(right_bound, prev_poses_ls);

  if (!ego_is_behind && !ego_is_far && prev_poses.size() > 1 && !prev_poses_across_bounds) {
    const auto first_idx =
      autoware::motion_utils::findNearestSegmentIndex(prev_poses, path.points.front().point.pose);
    const auto deviation = autoware::motion_utils::calcLateralOffset(
      prev_poses, path.points.front().point.pose.position);
    if (first_idx && deviation < params.max_reuse_deviation) {
      LineString2d path_ls;
      for (const auto & p : path.points) path_ls.push_back(convert_point(p.point.pose.position));
      for (auto idx = *first_idx; idx < prev_poses.size(); ++idx) {
        double lateral_offset = std::numeric_limits<double>::max();
        for (auto segment_idx = 0LU; segment_idx + 1 < path_ls.size(); ++segment_idx) {
          const auto projection = point_to_line_projection(
            convert_point(prev_poses[idx].position), path_ls[segment_idx],
            path_ls[segment_idx + 1]);
          lateral_offset = std::min(projection.distance, lateral_offset);
        }
        if (lateral_offset > params.max_reuse_deviation) break;
        cropped_poses.push_back(prev_poses[idx]);
        cropped_curvatures.push_back(prev_curvatures[idx]);
      }
    }
  }
  if (cropped_poses.empty()) {
    const auto resampled_path_points =
      autoware::motion_utils::resamplePath(path, params.resample_interval, true, true, false)
        .points;
    const auto cropped_path =
      params.max_path_arc_length <= 0.0
        ? resampled_path_points
        : autoware::motion_utils::cropForwardPoints(
            resampled_path_points, resampled_path_points.front().point.pose.position, 0,
            params.max_path_arc_length);
    for (const auto & p : cropped_path) cropped_poses.push_back(p.point.pose);
  } else {
    const auto initial_arc_length = autoware::motion_utils::calcArcLength(cropped_poses);
    const auto max_path_arc_length = autoware::motion_utils::calcArcLength(path.points);
    const auto first_arc_length = autoware::motion_utils::calcSignedArcLength(
      path.points, path.points.front().point.pose.position, cropped_poses.back().position);
    for (auto arc_length = first_arc_length + params.resample_interval;
         (params.max_path_arc_length <= 0.0 ||
          initial_arc_length + (arc_length - first_arc_length) <= params.max_path_arc_length) &&
         arc_length <= max_path_arc_length;
         arc_length += params.resample_interval)
      cropped_poses.push_back(
        autoware::motion_utils::calcInterpolatedPose(path.points, arc_length));
  }
  prev_poses = autoware::motion_utils::removeOverlapPoints(cropped_poses);
  prev_curvatures = cropped_curvatures;
}

double calculate_minimum_lane_width(
  const double curvature_radius, const DrivableAreaExpansionParameters & params)
{
  const auto k = curvature_radius;
  const auto a = params.vehicle_info.front_overhang_m + params.extra_front_overhang;
  const auto w = params.vehicle_info.vehicle_width_m + params.extra_width;
  const auto l = params.vehicle_info.wheel_base_m + params.extra_wheelbase;
  return (a * a + 2.0 * a * l + 2.0 * k * w + l * l + w * w) / (2.0 * k + w);
}

void calculate_bound_index_mappings(
  Expansion & expansion, const std::vector<Pose> & path_poses, const std::vector<Point> & bound,
  const Side side)
{
  size_t lb_idx = 0;
  auto & bound_indexes =
    (side == LEFT ? expansion.left_bound_indexes : expansion.right_bound_indexes);
  auto & bound_projections =
    (side == LEFT ? expansion.left_projections : expansion.right_projections);
  bound_indexes.resize(path_poses.size(), 0LU);
  bound_projections.resize(path_poses.size(), {{}, std::numeric_limits<double>::max()});
  for (auto path_idx = 0UL; path_idx < path_poses.size(); ++path_idx) {
    const auto path_p = convert_point(path_poses[path_idx].position);
    for (auto bound_idx = lb_idx; bound_idx + 1 < bound.size(); ++bound_idx) {
      const auto prev_p = convert_point(bound[bound_idx]);
      const auto next_p = convert_point(bound[bound_idx + 1]);
      const auto projection = point_to_segment_projection(path_p, prev_p, next_p);
      if (projection.distance < bound_projections[path_idx].distance) {
        bound_indexes[path_idx] = bound_idx;
        bound_projections[path_idx] = projection;
      }
    }
    lb_idx = bound_indexes[path_idx];
  }
}

void apply_arc_length_range_smoothing(
  Expansion & expansion, const std::vector<Point> & bound, const double arc_length_range,
  const Side side)
{
  auto & bound_expansions = side == LEFT ? expansion.left_distances : expansion.right_distances;
  if (arc_length_range <= 0.0 || bound.empty()) return;
  const auto original_expansions = bound_expansions;
  std::vector<double> arc_lengths(bound.size(), 0.0);
  for (size_t i = 1; i < bound.size(); ++i) {
    arc_lengths[i] = arc_lengths[i - 1] + autoware_utils::calc_distance2d(bound[i - 1], bound[i]);
  }
  // Include both endpoints and both directions. The former projection-index loop
  // skipped immediate neighbours/vertex zero and updated a vertex beyond the range.
  for (size_t i = 0; i < bound.size(); ++i) {
    for (size_t j = i; j < bound.size() && arc_lengths[j] - arc_lengths[i] <= arc_length_range; ++j) {
      bound_expansions[i] = std::max(bound_expansions[i], original_expansions[j]);
      bound_expansions[j] = std::max(bound_expansions[j], original_expansions[i]);
    }
  }
}

Expansion calculate_expansion(
  const std::vector<Pose> & path_poses, const std::vector<Point> & left_bound,
  const std::vector<Point> & right_bound, const std::vector<double> & curvatures,
  const DrivableAreaExpansionParameters & params)
{
  Expansion expansion;
  expansion.min_lane_widths.resize(path_poses.size(), 0.0);
  expansion.curvatures = curvatures;
  calculate_bound_index_mappings(expansion, path_poses, left_bound, LEFT);
  calculate_bound_index_mappings(expansion, path_poses, right_bound, RIGHT);
  for (auto path_idx = 0UL; path_idx < path_poses.size(); ++path_idx) {
    const auto original_width = expansion.left_projections[path_idx].distance +
                                expansion.right_projections[path_idx].distance;
    const bool vehicle_exceeds_lane = params.vehicle_info.vehicle_width_m > original_width;
    if (curvatures[path_idx] == 0.0) {
      // A bus wider than its reference lane still needs clearance on a straight.
      // Dropping to zero here pinches the corridor as its rear exits a turn.
      if (vehicle_exceeds_lane) {
        expansion.min_lane_widths[path_idx] =
          params.vehicle_info.vehicle_width_m + params.extra_width;
      }
      continue;
    }
    const auto curvature_radius = 1 / std::abs(curvatures[path_idx]);
    auto effective_params = params;
    if (!vehicle_exceeds_lane && curvatures[path_idx] >= -kTurnCurvatureThreshold) {
      // The VTD-specific extra clearance is only needed on right turns. Keep Autoware's original
      // swept-width calculation on straight and left-turn sections.
      effective_params.extra_width = 0.0;
    }
    expansion.min_lane_widths[path_idx] =
      calculate_minimum_lane_width(curvature_radius, effective_params);
  }
  return expansion;
}

void apply_bound_change_rate_limit(
  std::vector<double> & distances, const std::vector<Point> & bound, const double max_rate)
{
  if (distances.empty()) return;
  const auto apply_max_vel = [&](auto & exp, const auto from, const auto to) {
    if (exp[from] > exp[to]) {
      const auto arc_length = autoware_utils::calc_distance2d(bound[from], bound[to]);
      const auto smoothed_dist = exp[from] - arc_length * max_rate;
      exp[to] = std::max(exp[to], smoothed_dist);
    }
  };
  for (auto idx = 0LU; idx + 1 < distances.size(); ++idx) apply_max_vel(distances, idx, idx + 1);
  for (auto idx = distances.size() - 1; idx > 0; --idx) apply_max_vel(distances, idx, idx - 1);
}

void smooth_expansion_with_limits(
  std::vector<double> & distances, const std::vector<Point> & bound,
  const std::vector<Pose> & path_poses, const std::vector<double> & maximum_distances,
  const double max_rate, const double minimum_expansion)
{
  if (bound.empty() || path_poses.size() < 2) return;
  if (minimum_expansion <= 0.0 &&
      std::none_of(distances.begin(), distances.end(), [](double distance) { return distance > 0.0; })) {
    return;
  }
  LineString2d path;
  for (const auto & pose : path_poses) path.push_back(convert_point(pose.position));
  std::vector<double> original(bound.size()), requested(bound.size()), limits(bound.size());
  for (size_t i = 0; i < bound.size(); ++i) {
    original[i] = project_bound_on_path(convert_point(bound[i]), path).distance;
    const auto limit = std::max(0.0, maximum_distances[i]);
    const auto clearance = std::clamp(std::max(distances[i], minimum_expansion), 0.0, limit);
    requested[i] = original[i] + clearance;
    limits[i] = original[i] + limit;
  }
  const auto rate = std::max(0.0, max_rate);
  // Smooth the final lateral position, not just the added offset. Otherwise a
  // lateral join or a short indentation in the original map remains a notch.
  apply_bound_change_rate_limit(requested, bound, rate);
  // Propagate tight physical limits BEFORE clipping, so clipping cannot create
  // an isolated spike. This is the greatest rate-limited envelope below the caps.
  const auto taper_limit = [&](size_t from, size_t to) {
    limits[to] = std::min(
      limits[to], limits[from] + rate * autoware_utils::calc_distance2d(bound[from], bound[to]));
  };
  for (size_t i = 1; i < bound.size(); ++i) taper_limit(i - 1, i);
  for (size_t i = bound.size() - 1; i > 0; --i) taper_limit(i, i - 1);
  for (size_t i = 0; i < bound.size(); ++i) {
    distances[i] = std::clamp(
      std::min(requested[i], limits[i]) - original[i], 0.0,
      std::max(0.0, maximum_distances[i]));
  }
}

std::vector<double> calculate_maximum_distance(
  const std::vector<Point> & bound, const SegmentRtree & uncrossable_segments,
  const std::vector<Polygon2d> & uncrossable_polygons,
  const DrivableAreaExpansionParameters & params, const Side side,
  const std::vector<Pose> & path_poses)
{
  std::vector<double> maximum_distances(bound.size(), std::numeric_limits<double>::max());
  LineString2d path_ls;
  for (const auto & p : path_poses) path_ls.push_back(convert_point(p.position));
  LineString2d bound_ls;
  for (const auto & p : bound) bound_ls.push_back(convert_point(p));
  struct ObjectBox { double min_x, min_y, max_x, max_y; bool finite; };
  std::vector<ObjectBox> object_boxes;
  object_boxes.reserve(uncrossable_polygons.size());
  for (const auto & polygon : uncrossable_polygons) {
    ObjectBox box{INFINITY, INFINITY, -INFINITY, -INFINITY, !polygon.outer().empty()};
    for (const auto & p : polygon.outer()) {
      box.finite = box.finite && std::isfinite(p.x()) && std::isfinite(p.y());
      box.min_x = std::min(box.min_x, p.x()); box.max_x = std::max(box.max_x, p.x());
      box.min_y = std::min(box.min_y, p.y()); box.max_y = std::max(box.max_y, p.y());
    }
    object_boxes.push_back(box);
  }
  for (auto i = 0UL; i + 1 < bound_ls.size(); ++i) {
    const Segment2d segment_ls = {bound_ls[i], bound_ls[i + 1]};
    const auto segment_vector = segment_ls.second - segment_ls.first;
    const auto is_point_on_correct_side = [&](const Point2d & p) {
      const auto point_vector = p - segment_ls.first;
      const auto cross_product =
        (segment_vector.x() * point_vector.y() - segment_vector.y() * point_vector.x());
      return cross_product * (side == LEFT ? -1.0 : 1.0) <= 0.0;
    };
    const auto is_on_correct_side = [&](const Segment2d & segment) {
      return is_point_on_correct_side(segment.first) || is_point_on_correct_side(segment.second);
    };
    std::vector<Segment2d> query_result;
    boost::geometry::index::query(
      uncrossable_segments,
      boost::geometry::index::nearest(segment_ls, 1) &&
        boost::geometry::index::satisfies(is_on_correct_side),
      std::back_inserter(query_result));
    if (!query_result.empty()) {
      const auto bound_to_line_dist = boost::geometry::distance(segment_ls, query_result.front());
      const auto dist_limit = std::max(0.0, bound_to_line_dist - params.avoid_linestring_dist);
      for (const auto idx : {i, i + 1}) {
        auto point_limit = dist_limit;
        const auto other_idx = idx == i ? i + 1 : i;
        // A lane-corridor join can step laterally from the physical edge to an
        // internal lane boundary. The edge endpoint must remain fixed, but its
        // zero distance must not pin the internal endpoint too: that creates a
        // one-point notch in an otherwise expanded turn corridor. Only relax
        // this when the point expands back along the lateral connector.
        // Its path projection can tilt slightly as a bus enters a curve.
        if (bound_to_line_dist < 1e-6 && path_ls.size() > 1) {
          const auto projection = point_to_linestring_projection(bound_ls[idx], path_ls);
          const auto outward = bound_ls[idx] - projection.projected_point;
          const auto toward_other = bound_ls[other_idx] - bound_ls[idx];
          const auto outward_length = std::hypot(outward.x(), outward.y());
          const auto connector_length = std::hypot(toward_other.x(), toward_other.y());
          const auto dot = outward.x() * toward_other.x() + outward.y() * toward_other.y();
          if (outward_length > 1e-6 && connector_length > 1e-6 &&
              dot / (outward_length * connector_length) > 0.95) {
            std::vector<Segment2d> nearest;
            boost::geometry::index::query(
              uncrossable_segments, boost::geometry::index::nearest(bound_ls[idx], 1),
              std::back_inserter(nearest));
            if (!nearest.empty()) {
              point_limit = std::max(
                0.0, std::min(connector_length, boost::geometry::distance(bound_ls[idx], nearest.front())) -
                       params.avoid_linestring_dist);
            }
          }
        }
        maximum_distances[idx] = std::min(maximum_distances[idx], point_limit);
      }
    }
    // A polygon beyond this box cannot intersect the segment or reduce its
    // final expansion cap. Preserve every nearby polygon and the original
    // exact distance/intersection checks, including invalid input fallback.
    const auto limit = params.max_expansion_distance;
    const bool bounded = limit > 0.0 && std::isfinite(limit);
    const double min_x = std::nextafter(
      std::min(segment_ls.first.x(), segment_ls.second.x()) - limit, -INFINITY);
    const double min_y = std::nextafter(
      std::min(segment_ls.first.y(), segment_ls.second.y()) - limit, -INFINITY);
    const double max_x = std::nextafter(
      std::max(segment_ls.first.x(), segment_ls.second.x()) + limit, INFINITY);
    const double max_y = std::nextafter(
      std::max(segment_ls.first.y(), segment_ls.second.y()) + limit, INFINITY);
    for (size_t polygon_index = 0; polygon_index < uncrossable_polygons.size(); ++polygon_index) {
      const auto & uncrossable_poly = uncrossable_polygons[polygon_index];
      const auto & box = object_boxes[polygon_index];
      if (box.finite && bounded) {
        if (box.max_x < min_x || box.min_x > max_x || box.max_y < min_y || box.min_y > max_y) {
          continue;
        }
      }
      if (boost::geometry::intersects(uncrossable_poly.outer(), segment_ls)) {
        maximum_distances[i] = 0.0;
        maximum_distances[i + 1] = 0.0;
        break;
      }
      if (std::all_of(
            uncrossable_poly.outer().begin(), uncrossable_poly.outer().end(),
            is_point_on_correct_side)) {
        const auto bound_to_poly_dist = boost::geometry::distance(segment_ls, uncrossable_poly);
        maximum_distances[i] = std::min(maximum_distances[i], bound_to_poly_dist);
        maximum_distances[i + 1] = std::min(maximum_distances[i + 1], bound_to_poly_dist);
      }
    }
  }
  if (params.max_expansion_distance > 0.0)
    for (auto & d : maximum_distances) d = std::min(params.max_expansion_distance, d);
  return maximum_distances;
}

void expand_bound(
  std::vector<Point> & bound, const std::vector<Pose> & path_poses,
  const std::vector<double> & expansions)
{
  LineString2d path_ls;
  for (const auto & p : path_poses) path_ls.push_back(convert_point(p.position));
  for (auto idx = 0LU; idx < bound.size(); ++idx) {
    if (expansions[idx] > 0.0) {
      const auto bound_p = convert_point(bound[idx]);
      const auto projection = project_bound_on_path(bound_p, path_ls);
      if (projection.distance < 1e-6) continue;
      const auto expansion_ratio = (expansions[idx] + projection.distance) / projection.distance;
      const auto & path_p = projection.projected_point;
      auto expanded_p = lerp_point(path_p, bound_p, expansion_ratio);
      // push the bound again if it got too close to another part of the path
      const auto new_projection = project_bound_on_path(expanded_p, path_ls);
      if (new_projection.distance > 1e-6 && new_projection.distance < projection.distance) {
        const auto new_expansion_ratio = (projection.distance) / new_projection.distance;
        expanded_p = lerp_point(new_projection.projected_point, expanded_p, new_expansion_ratio);
      }
      // The correction above must not exceed the proven road/object clearance.
      const auto displacement = boost::geometry::distance(bound_p, expanded_p);
      if (displacement > expansions[idx]) {
        expanded_p = lerp_point(bound_p, expanded_p, expansions[idx] / displacement);
      }
      bound[idx].x = expanded_p.x();
      bound[idx].y = expanded_p.y();
    }
  }

  // Remove loops at the actual crossing, not by a shortcut between remote vertices.
  std::vector<Point> no_loop_bound;
  for (const auto & point : bound) {
    bool clipped = false;
    if (no_loop_bound.size() >= 3) {
      for (size_t i = 0; i + 2 < no_loop_bound.size(); ++i) {
        const auto crossing = autoware_utils::intersect(
          no_loop_bound[i], no_loop_bound[i + 1], no_loop_bound.back(), point);
        if (crossing) {
          no_loop_bound.resize(i + 1);
          no_loop_bound.push_back(*crossing);
          clipped = true;
          break;
        }
      }
    }
    if (!clipped || autoware_utils::calc_distance2d(no_loop_bound.back(), point) > 1e-6) {
      no_loop_bound.push_back(point);
    }
  }
  bound = no_loop_bound;
}

void preserve_lane_envelope(
  std::vector<Point> & expanded, const std::vector<Point> & original,
  const std::vector<Pose> & path_poses)
{
  if (original.size() < 2 || expanded.size() < 2 || path_poses.size() < 2) return;
  const auto record_failure = [&](const char * reason) {
    const char * directory = std::getenv("CARLA_DRIVABLE_DEBUG_DIR");
    if (!directory || !*directory) return;
    static std::atomic<size_t> captured{0};
    const size_t index = captured.fetch_add(1);
    if (index >= 500) return;
    // Opt-in simulation evidence only; never alter the conservative fallback.
    // Exact double coordinates allow the geometry operation to be replayed.
    try {
      std::filesystem::create_directories(directory);
      const auto time = std::chrono::system_clock::now().time_since_epoch();
      const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(time).count();
      std::ofstream out(std::filesystem::path(directory) /
        (std::to_string(ns) + "-" + std::to_string(index) + "-" + reason + ".csv"));
      out << std::setprecision(17) << "# " << reason << '\n';
      for (const auto & p : original) out << "O," << p.x << ',' << p.y << ',' << p.z << '\n';
      for (const auto & p : expanded) out << "E," << p.x << ',' << p.y << ',' << p.z << '\n';
      for (const auto & pose : path_poses) {
        const auto & p = pose.position;
        out << "P," << p.x << ',' << p.y << ',' << p.z << '\n';
      }
    } catch (const std::exception & e) {
      std::cerr << "[drivable_area_expansion] evidence write failed: " << e.what() << '\n';
    }
  };
  // Outward vertex offsets alone do not imply an outward polyline: a chord
  // across a concave corner (or removed loop) can cut through the original lane.
  // Union each half corridor with its original area, preserving the centre path.
  const auto polygon_with_spine = [&](const std::vector<Point> & bound, const std::vector<Pose> & spine) {
    Polygon2d result;
    for (const auto & p : bound) result.outer().push_back(convert_point(p));
    for (auto it = spine.rbegin(); it != spine.rend(); ++it) {
      result.outer().push_back(convert_point(it->position));
    }
    boost::geometry::correct(result);
    return result;
  };
  // Bounds include the vehicle overhang beyond the path endpoints. Closing
  // their half-polygons at the shorter path creates diagonal artificial caps.
  // A union of those caps can append the old boundary backwards across the
  // verified shoulder near the goal. First prove containment with both caps
  // at the same longitudinal extent; this does not move any published bound.
  auto extended_spine = path_poses;
  for (const bool front : {true, false}) {
    const auto index = front ? 0UL : path_poses.size() - 1;
    const auto neighbour = front ? 1UL : path_poses.size() - 2;
    const auto & end = path_poses[index].position;
    const auto & near = path_poses[neighbour].position;
    const double dx = end.x - near.x, dy = end.y - near.y;
    const double length = std::hypot(dx, dy);
    if (length < 1e-6) continue;
    double distance = 0.0;
    for (const auto & p : {front ? original.front() : original.back(),
                           front ? expanded.front() : expanded.back()}) {
      distance = std::max(distance, ((p.x - end.x) * dx + (p.y - end.y) * dy) / length);
    }
    auto pose = path_poses[index];
    pose.position.x += distance * dx / length;
    pose.position.y += distance * dy / length;
    if (distance > 0.0) {
      if (front) extended_spine.insert(extended_spine.begin(), pose);
      else extended_spine.push_back(pose);
    }
  }
  const auto open_before = polygon_with_spine(original, extended_spine);
  const auto open_after = polygon_with_spine(expanded, extended_spine);
  if (boost::geometry::is_valid(open_before) && boost::geometry::is_valid(open_after) &&
      boost::geometry::covered_by(open_before, open_after)) return;
  const auto polygon = [&](const std::vector<Point> & bound) {
    return polygon_with_spine(bound, extended_spine);
  };
  const auto before = polygon(original);
  auto after = polygon(expanded);
  if (!boost::geometry::is_valid(before)) return;
  const auto simple_open_expansion = [&]() {
    // Boost's tolerant turn classification also reports these millimetre cap
    // backtracks as open-line intersections. Use exact rational arithmetic for
    // the input doubles, with a cheap bounding-box rejection first. This runs
    // only on invalid half-polygons and accepts no geometric epsilon.
    using Exact = boost::multiprecision::cpp_rational;
    const auto orientation = [](const Point & a, const Point & b, const Point & c) {
      const Exact cross = (Exact(b.x)-Exact(a.x))*(Exact(c.y)-Exact(a.y)) -
                          (Exact(b.y)-Exact(a.y))*(Exact(c.x)-Exact(a.x));
      return cross > 0 ? 1 : (cross < 0 ? -1 : 0);
    };
    for (size_t i=0; i+1<expanded.size(); ++i) {
      for (size_t j=i+2; j+1<expanded.size(); ++j) {
        const auto & a=expanded[i]; const auto & b=expanded[i+1];
        const auto & c=expanded[j]; const auto & d=expanded[j+1];
        if (std::max(a.x,b.x)<std::min(c.x,d.x) || std::max(c.x,d.x)<std::min(a.x,b.x) ||
            std::max(a.y,b.y)<std::min(c.y,d.y) || std::max(c.y,d.y)<std::min(a.y,b.y)) continue;
        if (orientation(a,b,c)*orientation(a,b,d)<=0 &&
            orientation(c,d,a)*orientation(c,d,b)<=0) return false;
      }
    }
    return true;
  };
  bool clipped_cap = false;
  if (!boost::geometry::is_valid(after) && simple_open_expansion()) {
    // A sampled endpoint can double back across the artificial closing cap.
    // Clip that loop at its exact intersection, as for open-boundary loops in
    // expand_bound. Do not discard the entire verified shoulder because of a
    // cap far from ego. The candidate must be valid; the ordinary union below
    // still preserves the original corridor. A self-crossing open boundary
    // is not a cap artifact and must retain the original conservative fallback.
    // No clearance tolerance is used.
    auto clipped = expanded;
    for (const bool front : {true, false}) {
      if (clipped.size() < 3) break;
      const auto cap = front ? extended_spine.front().position : extended_spine.back().position;
      const auto endpoint = front ? clipped.front() : clipped.back();
      // A simple open boundary may weave across the same artificial cap more
      // than once. Trim through its last crossing from this endpoint, otherwise
      // the remaining crossing still invalidates the entire half corridor.
      for (size_t offset = clipped.size() - 2; offset > 0; --offset) {
        const size_t i = front ? offset : clipped.size() - 2 - offset;
        const auto crossing = autoware_utils::intersect(cap, endpoint, clipped[i], clipped[i+1]);
        if (!crossing) continue;
        if (front) {
          clipped.erase(clipped.begin(), clipped.begin() + static_cast<std::ptrdiff_t>(i+1));
          clipped.insert(clipped.begin(), *crossing);
        } else {
          clipped.resize(i+1);
          clipped.push_back(*crossing);
        }
        break;
      }
    }
    const auto candidate = polygon(clipped);
    if (boost::geometry::is_valid(candidate)) {
      expanded = std::move(clipped);
      after = candidate;
      clipped_cap = true;
    }
  }
  if (!boost::geometry::is_valid(after)) {
    record_failure("invalid_expanded_half");
    expanded = original;
    return;
  }
  if (boost::geometry::covered_by(before, after)) return;
  std::vector<Polygon2d> merged;
  boost::geometry::union_(before, after, merged);
  const auto area_roundoff = [](const Polygon2d & polygon) {
    // Boost's Cartesian area sums (x1+x2)*(y1-y2), then divides by two.
    // Bound the floating-point summation error by gamma_(n+3)*sum(abs(term)).
    // This is an arithmetic consistency test, not a geometric clearance or
    // polygon-validity tolerance. Those checks remain unchanged below.
    const auto & ring = polygon.outer();
    long double absolute_terms = 0.0L;
    for (size_t i = 1; i < ring.size(); ++i) {
      const long double x = static_cast<long double>(ring[i - 1].x()) + ring[i].x();
      const long double y = static_cast<long double>(ring[i - 1].y()) - ring[i].y();
      absolute_terms += std::abs(x * y);
    }
    const long double ne = (ring.size() + 3) * std::numeric_limits<double>::epsilon();
    return static_cast<double>((ne / (1.0L - ne)) * absolute_terms / 2.0L);
  };
  const auto minimum_union_area = std::max(
    boost::geometry::area(before) - area_roundoff(before),
    boost::geometry::area(after) - area_roundoff(after));
  const auto valid_union = [&]() {
    if (merged.size() != 1 || !merged.front().inners().empty() ||
        !boost::geometry::is_valid(merged.front()) ||
        boost::geometry::area(merged.front()) + area_roundoff(merged.front()) < minimum_union_area) {
      return false;
    }
    if (clipped_cap) {
      std::vector<Polygon2d> lost;
      boost::geometry::difference(before, merged.front(), lost);
      for (const auto & piece : lost) {
        if (boost::geometry::area(piece) > area_roundoff(before)) return false;
      }
    }
    return true;
  };
  if (!valid_union()) {
    // Both inputs share the centre path and its goal endpoint. Double-precision
    // overlay can create a tiny crossing or return a valid polygon that drops
    // part of an input corridor. A union cannot be smaller than either input;
    // require that necessary consistency check with its arithmetic error bound.
    // Direct covered_by tests can themselves fail at shared collinear caps.
    // Retry the same union with wider arithmetic;
    // keep the original validity checks after conversion to published doubles.
    using PrecisePolygon = boost::geometry::model::polygon<InitializedLongDoublePoint>;
    const auto precise = [](const Polygon2d & input) {
      PrecisePolygon output;
      for (const auto & point : input.outer()) {
        output.outer().emplace_back(point.x(), point.y());
      }
      return output;
    };
    std::vector<PrecisePolygon> precise_merged;
    boost::geometry::union_(precise(before), precise(after), precise_merged);
    if (precise_merged.size() == 1 && precise_merged.front().inners().empty()) {
      // Overlay can emit two centre-path endpoint vertices that differ only
      // below the resolution of the published double coordinates. Canonicalize
      // to those exact output coordinates and remove only exact consecutive
      // duplicates. Validate both the canonical precise polygon and the final
      // double polygon; never discard validity checks or fill excluded holes.
      PrecisePolygon canonical;
      Polygon2d result;
      for (const auto & point : precise_merged.front().outer()) {
        const double x = static_cast<double>(point.x);
        const double y = static_cast<double>(point.y);
        if (!result.outer().empty() && result.outer().back().x() == x &&
            result.outer().back().y() == y) continue;
        result.outer().emplace_back(x, y);
        canonical.outer().emplace_back(x, y);
      }
      if (boost::geometry::is_valid(canonical) && boost::geometry::is_valid(result)) {
        merged = {std::move(result)};
      }
    }
  }
  if (!valid_union()) {
    record_failure("invalid_half_union");
    expanded = original;
    return;
  }
  const auto & ring = merged.front().outer();
  const auto n = ring.size() - 1;
  const auto closest = [&](const Point & p) {
    size_t best = 0;
    for (size_t i = 1; i < n; ++i) {
      if (boost::geometry::distance(ring[i], convert_point(p)) <
          boost::geometry::distance(ring[best], convert_point(p))) best = i;
    }
    return best;
  };
  const auto start = closest(extended_spine.front().position);
  const auto finish = closest(extended_spine.back().position);
  if (start == finish) {
    record_failure("same_cap_endpoint");
    expanded = original;
    return;
  }
  LineString2d path;
  for (const auto & pose : extended_spine) path.push_back(convert_point(pose.position));
  std::vector<Point> candidates[2];
  double scores[2] = {0.0, 0.0};
  for (size_t direction = 0; direction < 2; ++direction) {
    for (auto i = (start + (direction == 0 ? 1 : n - 1)) % n;
         i != finish; i = (i + (direction == 0 ? 1 : n - 1)) % n) {
      const auto lateral_distance = project_bound_on_path(ring[i], path).distance;
      // Overlay arithmetic can leave two almost identical centre-path endpoint
      // vertices. Never let either become a lateral boundary closing the goal.
      if (lateral_distance < 1e-5) continue;
      Point p;
      p.x = ring[i].x(); p.y = ring[i].y();
      // Keep the elevation of the nearest original boundary point.
      const auto nearest = std::min_element(original.begin(), original.end(),
        [&](const auto & a, const auto & b) {
          return autoware_utils::calc_distance2d(a, p) <
                 autoware_utils::calc_distance2d(b, p);
        });
      p.z = nearest->z;
      if (candidates[direction].empty() ||
          autoware_utils::calc_distance2d(candidates[direction].back(), p) > 1e-5) {
        candidates[direction].push_back(p);
        scores[direction] += lateral_distance;
      }
    }
  }
  const auto & outer = candidates[scores[0] > scores[1] ? 0 : 1];
  if (outer.size() >= 2) expanded = outer;
}

std::vector<double> calculate_smoothed_curvatures(
  const std::vector<Pose> & poses, const size_t smoothing_window_size)
{
  const auto curvatures = autoware::motion_utils::calcCurvature(poses);
  std::vector<double> smoothed_curvatures(curvatures.size());
  for (auto i = 0UL; i < curvatures.size(); ++i) {
    auto sum = 0.0;
    const auto from_idx = (i >= smoothing_window_size ? i - smoothing_window_size : 0);
    const auto to_idx = std::min(i + smoothing_window_size, curvatures.size() - 1);
    for (auto j = from_idx; j <= to_idx; ++j) sum += curvatures[j];
    smoothed_curvatures[i] = sum / static_cast<double>(to_idx - from_idx + 1);
  }
  return smoothed_curvatures;
}
void calculate_expansion_distances(
  Expansion & expansion, const std::vector<double> & max_left_expansions,
  const std::vector<double> & max_right_expansions)
{
  expansion.left_distances.assign(max_left_expansions.size(), 0.0);
  expansion.right_distances.assign(max_right_expansions.size(), 0.0);
  // A lateral join has a fixed physical-edge endpoint and a movable internal
  // endpoint. Taking the MIN of their limits pins both and creates a notch.
  // Allocate the requested width, then cap EACH vertex by its own proven limit.
  // Shared vertices retain the largest request from adjacent path samples.
  const auto apply = [](auto & distances, const auto & limits, size_t idx, double request) {
    for (const auto vertex : {idx, idx + 1}) {
      distances[vertex] = std::max(distances[vertex], std::min(request, limits[vertex]));
    }
  };
  for (auto path_idx = 0UL; path_idx < expansion.min_lane_widths.size(); ++path_idx) {
    const auto left_idx = expansion.left_bound_indexes[path_idx];
    const auto right_idx = expansion.right_bound_indexes[path_idx];
    const auto original_width = expansion.left_projections[path_idx].distance +
                                expansion.right_projections[path_idx].distance;
    const auto request = expansion.min_lane_widths[path_idx] - original_width;
    if (request <= 0.0) continue;
    const auto left_limit = std::max(max_left_expansions[left_idx], max_left_expansions[left_idx + 1]);
    const auto right_limit = std::max(max_right_expansions[right_idx], max_right_expansions[right_idx + 1]);
    double left, right;
    if (expansion.curvatures[path_idx] < -kTurnCurvatureThreshold) {
      left = std::min(left_limit, request);
      right = std::min(right_limit, request - left);
    } else {
      left = std::min(left_limit, request / 2.0);
      right = std::min(right_limit, request - left);
      left = std::min(left_limit, request - right);
    }
    apply(expansion.left_distances, max_left_expansions, left_idx, left);
    apply(expansion.right_distances, max_right_expansions, right_idx, right);
  }
}

void add_bound_point(std::vector<Point> & bound, const Pose & pose, const double min_bound_interval)
{
  const auto p = convert_point(pose.position);
  PointDistance nearest_projection;
  nearest_projection.distance = std::numeric_limits<double>::infinity();
  size_t nearest_idx = 0UL;
  for (auto i = 0UL; i + 1 < bound.size(); ++i) {
    const auto prev_p = convert_point(bound[i]);
    const auto next_p = convert_point(bound[i + 1]);
    const auto projection = point_to_segment_projection(p, prev_p, next_p);
    if (projection.distance < nearest_projection.distance) {
      nearest_projection = projection;
      nearest_idx = i;
    }
  }
  Point new_point;
  new_point.x = nearest_projection.point.x();
  new_point.y = nearest_projection.point.y();
  new_point.z = bound[nearest_idx].z;
  if (
    autoware_utils::calc_distance2d(new_point, bound[nearest_idx]) > min_bound_interval &&
    autoware_utils::calc_distance2d(new_point, bound[nearest_idx + 1]) > min_bound_interval) {
    bound.insert(bound.begin() + nearest_idx + 1, new_point);
  }
}

void add_bound_points(
  std::vector<Point> & left_bound, std::vector<Point> & right_bound,
  const std::vector<Pose> & path_poses, const double min_bound_interval)
{
  for (const auto & p : path_poses) {
    add_bound_point(left_bound, p, min_bound_interval);
    add_bound_point(right_bound, p, min_bound_interval);
  }
}

// Expansion limits alone cannot protect an object already inside the original
// multi-lane corridor. Expose stationary parallel vehicles to the path optimizer
// before the longitudinal stop planner has to intervene.
// Inspect the regulatory line itself, not a fixed distance along a particular route.
// An aligned passenger car wholly across the lateral gap at the same stop line
// is already constrained by the object box, the MPT body and the velocity planner.
static bool parallel_signal_queue(
  const lanelet::LaneletMap * map, const PathWithLaneId & path, size_t index,
  const Pose & pose, double length, double width, double side, double lateral)
{
  if (!map || path.points.at(index).lane_ids.empty()) return false;
  const auto & ref = path.points.at(index).point.pose;
  const double yaw = tf2::getYaw(ref.orientation);
  const double delta = tf2::getYaw(pose.orientation) - yaw;
  if (std::cos(delta) < std::cos(M_PI / 60.0)) return false;
  const double projected_half =
    (width * std::abs(std::cos(delta)) + length * std::abs(std::sin(delta))) / 2.;
  // The nominal 40 cm must already exist at the lane reference. Do not
  // reclassify a cut-in, encroaching queue or an ambiguous path as parallel.
  if (std::abs(lateral) - projected_half < side + 0.40) return false;
  for (const auto id : path.points.at(index).lane_ids) {
    if (!map->laneletLayer.exists(id)) continue;
    const auto lane = map->laneletLayer.get(id);
    for (const auto & light : lane.regulatoryElementsAs<lanelet::TrafficLight>()) {
      const auto line = light->stopLine();
      if (!line || line->size() < 2) continue;
      const auto & a = line->front();
      const auto & b = line->back();
      const double dx = b.x() - a.x(), dy = b.y() - a.y();
      const double span = std::hypot(dx, dy);
      if (span < width) continue;
      const double tx = dx / span, ty = dy / span;
      if (std::abs(tx * std::cos(yaw) + ty * std::sin(yaw)) > std::sin(M_PI / 60.)) continue;
      const double along = (pose.position.x - a.x()) * tx + (pose.position.y - a.y()) * ty;
      if (along < projected_half || along > span - projected_half) continue;
      const double gap = (a.x() + tx * along - pose.position.x) * std::cos(yaw) +
        (a.y() + ty * along - pose.position.y) * std::sin(yaw) - length / 2.;
      if (gap >= 0. && gap <= length / 2.) return true;
    }
  }
  return false;
}

void clip_stationary_adjacent_vehicles(
  PathWithLaneId & path, const autoware_perception_msgs::msg::PredictedObjects & objects,
  const DrivableAreaExpansionParameters & params, const lanelet::LaneletMap * map)
{
  if (!params.object_exclusion.exclude_static || path.points.size() < 2 ||
      path.left_bound.size() < 2 || path.right_bound.size() < 2) return;
  using Classification = autoware_perception_msgs::msg::ObjectClassification;
  std::vector<DrivableAreaInfo::Obstacle> obstacles;
  const auto & margins = params.object_exclusion;
  for (const auto & object : objects.objects) {
    if (object.classification.empty() || object.shape.type != object.shape.BOUNDING_BOX) continue;
    const auto label = object.classification.front().label;
    if (label != Classification::CAR && label != Classification::BUS &&
        label != Classification::TRUCK && label != Classification::TRAILER) continue;
    const auto & k = object.kinematics;
    const auto & velocity = k.initial_twist_with_covariance.twist.linear;
    if (std::hypot(velocity.x, velocity.y, velocity.z) >= 0.1) continue;
    const auto & pose = k.initial_pose_with_covariance.pose;
    const auto & size = object.shape.dimensions;
    if (!(size.x > 0 && size.y > 0 && size.z > 0)) continue;
    const auto index = autoware::motion_utils::findNearestIndex(path.points, pose.position);
    const auto & reference = path.points[index].point.pose;
    const auto dz = pose.position.z - reference.position.z;
    if (dz - size.z / 2 > params.vehicle_info.max_height_offset_m ||
        dz + size.z / 2 < params.vehicle_info.min_height_offset_m) continue;
    const double yaw = tf2::getYaw(reference.orientation);
    if (std::cos(tf2::getYaw(pose.orientation) - yaw) < std::cos(M_PI / 12.)) continue;
    const double dx = pose.position.x - reference.position.x;
    const double dy = pose.position.y - reference.position.y;
    const double lateral = -dx * std::sin(yaw) + dy * std::cos(yaw);
    const double side = lateral > 0 ? params.vehicle_info.max_lateral_offset_m :
                                     -params.vehicle_info.min_lateral_offset_m;
    const double half_width = size.y * 0.5;
    // Only carve a side obstruction close enough to intrude into the planned
    // body margin. In-lane lead vehicles retain their normal following policy.
    if (std::abs(lateral) < side || std::abs(lateral) > side + half_width +
        std::max(margins.left_offset, margins.right_offset) + size.x * std::sin(M_PI / 12.) / 2)
      continue;
    const auto front = size.x / 2 + margins.front_offset;
    const auto rear = -size.x / 2 - margins.rear_offset;
    // A parallel queue on a different approach lane does not change the
    // road edge when it starts rolling. Leave these actors in perception
    // and in the time-dependent swept collision checks. The map-less
    // fallback, intruding vehicles and in-lane obstructions are unchanged.
    if (label == Classification::CAR &&
        parallel_signal_queue(map, path, index, pose, size.x, size.y, side, lateral)) continue;
    const auto left = half_width + margins.left_offset;
    const auto right = -half_width - margins.right_offset;
    Polygon2d body;
    body.outer() = {{front,left},{front,right},{rear,right},{rear,left},{front,left}};
    obstacles.push_back({pose, create_footprint(pose, body), lateral > 0});
  }
  utils::extractObstaclesFromDrivableArea(path, obstacles);
}

void clip_stationary_adjacent_vehicles(
  PathWithLaneId & path, const autoware_perception_msgs::msg::PredictedObjects & objects,
  const DrivableAreaExpansionParameters & params)
{
  clip_stationary_adjacent_vehicles(path, objects, params, nullptr);
}

void expand_drivable_area(
  PathWithLaneId & path,
  const std::shared_ptr<const autoware::behavior_path_planner::PlannerData> planner_data)
{
  // skip if no bounds or not enough points to calculate path curvature
  if (path.points.size() < 3 || path.left_bound.empty() || path.right_bound.empty()) return;
  autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch;
  stop_watch.tic("overall");
  stop_watch.tic("preprocessing");
  const auto & params = planner_data->drivable_area_expansion_parameters;
  const char * trace_directory = std::getenv("CARLA_DRIVABLE_DEBUG_DIR");
  const bool capture_outside = std::getenv("CARLA_DRIVABLE_CAPTURE_OUTSIDE") != nullptr;
  const auto & trace_ego = planner_data->self_odometry->pose.pose.position;
  const bool trace_stages = trace_directory && *trace_directory && (capture_outside ||
    (trace_ego.x > -110.0 && trace_ego.x < -90.0 && trace_ego.y > -6.0 && trace_ego.y < 0.0));
  std::vector<Point> trace_margin, trace_expanded, trace_preserved;
  std::vector<Point> trace_road_left, trace_road_right, trace_right_preserved;
  MultiPolygon2d trace_reference;
  std::vector<Pose> full_path_poses;
  full_path_poses.reserve(path.points.size());
  for (const auto & point : path.points) full_path_poses.push_back(point.point.pose);
  const auto & route_handler = *planner_data->route_handler;
  const auto uncrossable_segments = extract_uncrossable_segments(
    *route_handler.getLaneletMapPtr(), planner_data->self_odometry->pose.pose.position, params);
  const auto preprocessing_ms = stop_watch.toc("preprocessing");
  stop_watch.tic("crop");
  std::vector<Pose> path_poses = planner_data->drivable_area_expansion_prev_path_poses;
  std::vector<double> curvatures = planner_data->drivable_area_expansion_prev_curvatures;

  reuse_previous_poses(
    path, path_poses, curvatures, planner_data->self_odometry->pose.pose.position, params);
  const auto crop_ms = stop_watch.toc("crop");
  const auto uncrossable_polygons = create_object_footprints(
    *planner_data->dynamic_object, params, planner_data->self_odometry->pose.pose, path_poses,
    planner_data->self_odometry->pose.covariance);
  add_bound_points(path.left_bound, path.right_bound, path_poses, params.min_bound_interval);
  const auto unexpanded_path = path;
  // Where the route already provides several lanes on one side, no
  // curvature expansion across their outer edge is needed on a straight.
  // Limit additions only. Never import opposite or unconnected lanes.
  const auto keep_outer_edge = [&](const auto & bound, auto & limits) {
    const double width = params.vehicle_info.max_lateral_offset_m -
      params.vehicle_info.min_lateral_offset_m;
    if (width <= 0. || bound.size() != limits.size()) return;
    for (size_t i=1; i+1<bound.size(); ++i) {
      const auto & pt = bound[i];
      const auto k = autoware::motion_utils::findNearestIndex(path.points, pt);
      const auto & pose = path.points[k].point.pose;
      const double yaw = tf2::getYaw(pose.orientation);
      const double lateral = (pt.y-pose.position.y)*std::cos(yaw) -
        (pt.x-pose.position.x)*std::sin(yaw);
      if (std::abs(lateral) < width*1.25) continue;
      const auto angle = std::atan2(bound[i+1].y-bound[i-1].y,bound[i+1].x-bound[i-1].x);
      if (std::cos(angle-yaw)>0.995) limits[i]=0.;
    }
  };


  stop_watch.tic("curvatures_expansion");
  // Only add curvatures for the new points. Curvatures of reused path points are not updated.
  try {
    if (path_poses.size() > curvatures.size()) {
      const auto new_curvatures =
        calculate_smoothed_curvatures(path_poses, params.curvature_average_window);
      const auto first_new_point_idx = curvatures.size();
      curvatures.insert(
        curvatures.end(), new_curvatures.begin() + first_new_point_idx, new_curvatures.end());
    }
  } catch (const std::exception & e) {
    std::cerr << "[drivable_area_expansion] could not calculate path curvatures\n";
    curvatures.resize(path_poses.size(), 0.0);
  }
  const auto left_before_verified_margin = path.left_bound;
  const auto right_before_verified_margin = path.right_bound;
  apply_verified_straight_margins(
    path.left_bound, *route_handler.getLaneletMapPtr(), uncrossable_polygons, path_poses);
  apply_verified_straight_margins(
    path.right_bound, *route_handler.getLaneletMapPtr(), uncrossable_polygons, path_poses);
  if (trace_stages) trace_margin = path.left_bound;
  auto expansion =
    calculate_expansion(path_poses, path.left_bound, path.right_bound, curvatures, params);
  const auto curvature_expansion_ms = stop_watch.toc("curvatures_expansion");

  stop_watch.tic("max_dist");
  auto max_left_expansions = calculate_maximum_distance(
    path.left_bound, uncrossable_segments, uncrossable_polygons, params, LEFT, full_path_poses);
  auto max_right_expansions = calculate_maximum_distance(
    path.right_bound, uncrossable_segments, uncrossable_polygons, params, RIGHT, full_path_poses);
  keep_outer_edge(unexpanded_path.left_bound, max_left_expansions);
  keep_outer_edge(unexpanded_path.right_bound, max_right_expansions);
  // The verified pavement margin has already consumed all proven space beyond
  // that map edge. The original edge is now behind the bound and no longer found
  // by the outward-only search; do not add a second unverified expansion there.
  for (size_t i = 0; i < path.left_bound.size(); ++i) {
    if (autoware_utils::calc_distance2d(path.left_bound[i], left_before_verified_margin[i]) > 1e-6) {
      max_left_expansions[i] = 0.0;
    }
  }
  for (size_t i = 0; i < path.right_bound.size(); ++i) {
    if (autoware_utils::calc_distance2d(path.right_bound[i], right_before_verified_margin[i]) > 1e-6) {
      max_right_expansions[i] = 0.0;
    }
  }
  const auto max_dist_ms = stop_watch.toc("max_dist");

  calculate_expansion_distances(expansion, max_left_expansions, max_right_expansions);
  apply_arc_length_range_smoothing(expansion, path.left_bound, params.arc_length_range, LEFT);
  apply_arc_length_range_smoothing(expansion, path.right_bound, params.arc_length_range, RIGHT);

  stop_watch.tic("smooth");
  smooth_expansion_with_limits(
    expansion.left_distances, path.left_bound, full_path_poses, max_left_expansions,
    params.max_bound_rate, std::max(0.0, params.extra_width) / 2.0);
  smooth_expansion_with_limits(
    expansion.right_distances, path.right_bound, full_path_poses, max_right_expansions,
    params.max_bound_rate, std::max(0.0, params.extra_width) / 2.0);
  const auto smooth_ms = stop_watch.toc("smooth");
  // reapply expansion limits that may have been broken by the previous smoothing
  for (auto i = 0LU; i < expansion.left_distances.size(); ++i)
    expansion.left_distances[i] = std::min(expansion.left_distances[i], max_left_expansions[i]);
  for (auto i = 0LU; i < expansion.right_distances.size(); ++i)
    expansion.right_distances[i] = std::min(expansion.right_distances[i], max_right_expansions[i]);

  stop_watch.tic("expand");
  expand_bound(path.left_bound, full_path_poses, expansion.left_distances);
  expand_bound(path.right_bound, full_path_poses, expansion.right_distances);
  if (trace_stages) trace_expanded = path.left_bound;
  preserve_lane_envelope(path.left_bound, left_before_verified_margin, full_path_poses);
  preserve_lane_envelope(path.right_bound, right_before_verified_margin, full_path_poses);
  if (trace_stages) {
    trace_preserved = path.left_bound;
    trace_right_preserved = path.right_bound;
  }
  if (!uncrossable_polygons.empty()) {
    // Compute the road-only ceiling independently; it is never published by
    // itself. Object predictions are subtracted from every proposed addition.
    // This repairs a tapered dynamic cap cutting into a collision-free reference
    // footprint after a crossing vehicle has passed behind the bus.
    auto road_path = unexpanded_path;
    apply_verified_straight_margins(
      road_path.left_bound, *route_handler.getLaneletMapPtr(), {}, path_poses);
    apply_verified_straight_margins(
      road_path.right_bound, *route_handler.getLaneletMapPtr(), {}, path_poses);
    auto road_expansion = calculate_expansion(
      path_poses, road_path.left_bound, road_path.right_bound, curvatures, params);
    auto road_left_limits = calculate_maximum_distance(
      road_path.left_bound, uncrossable_segments, {}, params, LEFT, full_path_poses);
    auto road_right_limits = calculate_maximum_distance(
      road_path.right_bound, uncrossable_segments, {}, params, RIGHT, full_path_poses);
    for (size_t i = 0; i < road_path.left_bound.size(); ++i) {
      if (autoware_utils::calc_distance2d(
            road_path.left_bound[i], unexpanded_path.left_bound[i]) > 1e-6) road_left_limits[i] = 0.0;
    }
    for (size_t i = 0; i < road_path.right_bound.size(); ++i) {
      if (autoware_utils::calc_distance2d(
            road_path.right_bound[i], unexpanded_path.right_bound[i]) > 1e-6) road_right_limits[i] = 0.0;
    }
    keep_outer_edge(unexpanded_path.left_bound, road_left_limits);
    keep_outer_edge(unexpanded_path.right_bound, road_right_limits);
    calculate_expansion_distances(road_expansion, road_left_limits, road_right_limits);
    apply_arc_length_range_smoothing(road_expansion, road_path.left_bound, params.arc_length_range, LEFT);
    apply_arc_length_range_smoothing(road_expansion, road_path.right_bound, params.arc_length_range, RIGHT);
    smooth_expansion_with_limits(
      road_expansion.left_distances, road_path.left_bound, full_path_poses,
      road_left_limits, params.max_bound_rate, std::max(0.0, params.extra_width) / 2.0);
    smooth_expansion_with_limits(
      road_expansion.right_distances, road_path.right_bound, full_path_poses,
      road_right_limits, params.max_bound_rate, std::max(0.0, params.extra_width) / 2.0);
    expand_bound(road_path.left_bound, full_path_poses, road_expansion.left_distances);
    expand_bound(road_path.right_bound, full_path_poses, road_expansion.right_distances);
    preserve_lane_envelope(road_path.left_bound, unexpanded_path.left_bound, full_path_poses);
    preserve_lane_envelope(road_path.right_bound, unexpanded_path.right_bound, full_path_poses);
    if (trace_stages) {
      trace_road_left = road_path.left_bound;
      trace_road_right = road_path.right_bound;
    }

    const auto & vehicle = params.vehicle_info;
    const double front = vehicle.wheel_base_m + vehicle.front_overhang_m +
      params.extra_front_overhang + params.extra_wheelbase;
    const double rear = -vehicle.rear_overhang_m;
    const double left = vehicle.wheel_tread_m / 2.0 + vehicle.left_overhang_m +
      std::max(0.0, params.extra_width) / 2.0;
    const double right = -vehicle.wheel_tread_m / 2.0 - vehicle.right_overhang_m -
      std::max(0.0, params.extra_width) / 2.0;
    Polygon2d reference_body;
    reference_body.outer() = {{front,left},{front,right},{rear,right},{rear,left},{front,left}};
    LineString2d centre;
    for (const auto & pose : full_path_poses) centre.push_back(convert_point(pose.position));
    const double ego_arc = point_to_linestring_projection(
      convert_point(planner_data->self_odometry->pose.pose.position), centre).arc_length;
    // Bound the geometric workload to nearby reference poses.
    MultiPolygon2d reference_footprints;
    Polygon2d previous_footprint;
    double arc = 0.0;
    const double length = vehicle.vehicle_length_m;
    for (size_t i = 0; i < full_path_poses.size(); ++i) {
      if (i > 0) arc += autoware_utils::calc_distance2d(full_path_poses[i-1], full_path_poses[i]);
      if (arc >= ego_arc-length && arc <= ego_arc+2.0*length) {
        auto footprint = create_footprint(full_path_poses[i], reference_body);
        // On tight turns the corners between discrete reference poses otherwise
        // form a sawtooth boundary. Propose their connecting hull; additions
        // are still clipped to the independent road ceiling and all objects.
        if (!previous_footprint.outer().empty()) {
          MultiPolygon2d adjacent{previous_footprint, footprint};
          Polygon2d sweep;
          boost::geometry::convex_hull(adjacent, sweep);
          reference_footprints.push_back(std::move(sweep));
        } else {
          reference_footprints.push_back(footprint);
        }
        previous_footprint = std::move(footprint);
      }
    }
    // A crossing object's forecast can temporarily taper the corridor through
    // the pose already reached by the long bus. The lane-centre reference alone
    // may not cover that pose on a turn. Propose its envelope too, but NEVER
    // publish it directly: preserve_free_reference_envelope intersects every
    // addition with the independently calculated road ceiling and subtracts
    // every current/predicted object footprint, including existing margins.
    // Its exact road/obstacle checks and the optimizer's body check still apply.
    // Thus an off-road pose or an occupied region cannot justify extra space.
    auto current_body = reference_body;
    // A local-only proposal has no preceding path footprint to cover its rear.
    // Reserve the configured longitudinal clearance at that end too, so the
    // conservative overlay inset cannot cut the actual body. This remains only
    // a proposal: road and object clipping below are unchanged.
    for (auto & p : current_body.outer()) {
      if (p.x() == rear) p.x() -= std::max(0.0, params.extra_front_overhang);
    }
    const auto current_reference = create_footprint(
      planner_data->self_odometry->pose.pose, current_body);
    reference_footprints.push_back(current_reference);
    if (trace_stages) trace_reference = reference_footprints;
    const auto before_left = path.left_bound, before_right = path.right_bound;
    const auto restore_free_space = [&](auto & bound, const auto & road_bound) {
      if (!preserve_free_reference_envelope(
          bound, road_bound, full_path_poses, reference_footprints, uncrossable_polygons)) {
        // Remote proposals can form holes or ambiguous shared-edge overlays.
        // Retry a smaller proposal around the current pose; retain exactly the
        // same road, obstacle, topology and original-corridor preservation checks.
        preserve_free_reference_envelope(
          bound, road_bound, full_path_poses, {current_reference}, uncrossable_polygons);
      }
    };
    restore_free_space(path.left_bound, road_path.left_bound);
    restore_free_space(path.right_bound, road_path.right_bound);
    Polygon2d whole;
    for (const auto & p : path.left_bound) whole.outer().push_back(convert_point(p));
    for (auto it = path.right_bound.rbegin(); it != path.right_bound.rend(); ++it) {
      whole.outer().push_back(convert_point(*it));
    }
    boost::geometry::correct(whole);
    if (!boost::geometry::is_valid(whole)) {
      path.left_bound = before_left; path.right_bound = before_right;
    }
  }
  if (autoware::path_optimizer::rosa::matches(params.vehicle_info)) {
    autoware::path_optimizer::rosa::capOuterRoad(path.right_bound);
  }
  clip_stationary_adjacent_vehicles(
    path, *planner_data->dynamic_object, params, route_handler.getLaneletMapPtr().get());
  const auto expand_ms = stop_watch.toc("expand");

  bool record_stages = trace_stages;
  if (record_stages && capture_outside) {
    // Diagnostic predicate only. No published boundary or planner decision is
    // changed; retain every frame whose exact current body is not contained.
    const auto & vehicle = params.vehicle_info;
    const double front = vehicle.wheel_base_m + vehicle.front_overhang_m;
    const double rear = -vehicle.rear_overhang_m;
    const double left = vehicle.wheel_tread_m / 2.0 + vehicle.left_overhang_m;
    const double right = -vehicle.wheel_tread_m / 2.0 - vehicle.right_overhang_m;
    Polygon2d body;
    body.outer() = {{front,left},{front,right},{rear,right},{rear,left},{front,left}};
    Polygon2d corridor;
    for (const auto & p : path.left_bound) corridor.outer().push_back(convert_point(p));
    for (auto it = path.right_bound.rbegin(); it != path.right_bound.rend(); ++it)
      corridor.outer().push_back(convert_point(*it));
    boost::geometry::correct(corridor);
    record_stages = !boost::geometry::is_valid(corridor) || !boost::geometry::covered_by(
      create_footprint(planner_data->self_odometry->pose.pose, body), corridor);
  }
  if (record_stages) {
    static std::atomic<size_t> stage_captures{0};
    static const size_t stage_capture_limit = []() -> size_t {
      const char * text = std::getenv("CARLA_DRIVABLE_CAPTURE_LIMIT");
      if (!text) return 500;
      char * end = nullptr;
      const auto limit = std::strtoul(text, &end, 10);
      return end != text && *end == '\0' && limit > 0 && limit <= 10000 ? limit : 500;
    }();
    if (stage_captures.fetch_add(1) < stage_capture_limit) {
      try {
        std::filesystem::create_directories(trace_directory);
        const auto stamp = planner_data->self_odometry->header.stamp;
        std::ofstream out(std::filesystem::path(trace_directory) /
          ("stages-" + std::to_string(stamp.sec) + "-" + std::to_string(stamp.nanosec) + ".csv"));
        out << std::setprecision(17);
        const auto write_points = [&](const char kind, const auto & points) {
          for (const auto & p : points) out << kind << ',' << p.x << ',' << p.y << ',' << p.z << '\n';
        };
        write_points('O', left_before_verified_margin);
        write_points('M', trace_margin);
        write_points('X', trace_expanded);
        write_points('L', trace_preserved);
        write_points('F', path.left_bound);
        write_points('o', right_before_verified_margin);
        write_points('l', trace_right_preserved);
        write_points('f', path.right_bound);
        write_points('C', trace_road_left);
        write_points('c', trace_road_right);
        const auto write_polygons = [&](const char kind, const auto & polygons) {
          for (size_t i = 0; i < polygons.size(); ++i) {
            for (const auto & p : polygons[i].outer())
              out << kind << ',' << i << ',' << p.x() << ',' << p.y() << '\n';
          }
        };
        write_polygons('B', uncrossable_polygons);
        write_polygons('V', trace_reference);
        const auto & ego = planner_data->self_odometry->pose.pose;
        out << "E," << ego.position.x << ',' << ego.position.y << ',' << ego.position.z
            << ',' << ego.orientation.x << ',' << ego.orientation.y << ','
            << ego.orientation.z << ',' << ego.orientation.w << '\n';
        for (const auto & p : full_path_poses) {
          out << "P," << p.position.x << ',' << p.position.y << ',' << p.position.z << '\n';
        }
        for (const auto & p : path_poses) {
          out << "R," << p.position.x << ',' << p.position.y << ',' << p.position.z << '\n';
        }
      } catch (const std::exception & e) {
        std::cerr << "[drivable_area_expansion] stage evidence write failed: " << e.what() << '\n';
      }
    }
  }

  const auto total_ms = stop_watch.toc("overall");
  if (params.print_runtime)
    std::printf(
      "Total runtime(ms): %2.2f\n\tPreprocessing: %2.2f\n\tCrop: %2.2f\n\tCurvature expansion: "
      "%2.2f\n\tMaximum expansion: %2.2f\n\tSmoothing: %2.2f\n\tExpansion: %2.2f\n\n",
      total_ms, preprocessing_ms, crop_ms, curvature_expansion_ms, max_dist_ms, smooth_ms,
      expand_ms);
  planner_data->drivable_area_expansion_prev_path_poses = path_poses;
  planner_data->drivable_area_expansion_prev_curvatures = curvatures;
}
}  // namespace autoware::behavior_path_planner::drivable_area_expansion
