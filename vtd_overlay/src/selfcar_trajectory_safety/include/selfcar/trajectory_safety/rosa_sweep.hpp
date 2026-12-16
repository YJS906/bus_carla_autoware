// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "rosa_contour.hpp"
#include <autoware/motion_velocity_planner_common/polygon_utils.hpp>
#include <autoware_utils_geometry/geometry.hpp>

namespace selfcar::trajectory_safety
{
// Preserve upstream nominal + converging error poses, curvature corrections
// and adjacent-step hulls. Never approximate the two asymmetric sides by w/2.
enum class SweepSection { Whole, Cabin, Front };
inline std::vector<autoware_utils_geometry::Polygon2d> rosaSweeps(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & points,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle,
  const geometry_msgs::msg::Pose & ego_pose, double margin, double convergence, double scale,
  SweepSection section = SweepSection::Whole)
{
  namespace bg = boost::geometry;
  namespace util = autoware::motion_velocity_planner::polygon_utils;
  using autoware_utils_geometry::Polygon2d;
  const auto poses = util::calculate_error_poses(points, ego_pose, convergence);
  const auto off = scale > 0. ? util::calc_front_outer_wheel_off_tracking(points, vehicle)
                             : std::vector<double>(points.size(), 0.);
  const auto outline = autoware::path_optimizer::rosa::outline(vehicle, 0.);
  std::vector<Polygon2d> result;
  result.reserve(points.size());
  Polygon2d previous;
  for (size_t i=0; i<points.size(); ++i) {
    Polygon2d current;
    const auto add = [&](const geometry_msgs::msg::Pose & pose) {
      for (const auto & [x,y] : outline) {
        // The first station has vertices on both sides of the vehicle.
        // Share that full cross section between adjacent convex sweeps.
        constexpr double split = autoware::path_optimizer::rosa::stations[0].x;
        if ((section == SweepSection::Cabin && x > split) ||
            (section == SweepSection::Front && x < split)) continue;
        const auto pad = margin + scale * std::max(y>0 ? off[i] : -off[i], 0.);
        const auto pt = autoware_utils_geometry::calc_offset_pose(
          pose, x, y + std::copysign(pad,y), 0.).position;
        current.outer().emplace_back(pt.x, pt.y);
      }
    };
    add(points[i].pose);
    if (i<poses.size()) add(poses[i]);
    if (i==0) add(ego_pose);
    bg::append(previous,current.outer());
    result.emplace_back();
    bg::convex_hull(previous,result.back());
    bg::correct(result.back());
    previous=std::move(current);
  }
  return result;
}
}
