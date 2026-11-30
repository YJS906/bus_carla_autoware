// SPDX-License-Identifier: Apache-2.0
#include "autoware/behavior_path_lane_change_module/utils/measured_curb.hpp"

#include <boost/geometry/algorithms/intersects.hpp>
#include <boost/geometry/geometries/box.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/segment.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace autoware::behavior_path_planner::utils::lane_change
{
std::optional<lanelet::Id> crossed_measured_curb(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  const size_t first, const size_t last, const lanelet::LaneletMap & map,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle)
{
  if (first > last || last >= path.points.size()) return std::nullopt;
  using XY = boost::geometry::model::d2::point_xy<double>;
  const boost::geometry::model::box<XY> body{
    {vehicle.min_longitudinal_offset_m, vehicle.min_lateral_offset_m},
    {vehicle.max_longitudinal_offset_m, vehicle.max_lateral_offset_m}};
  const double radius = std::hypot(
    std::max(-vehicle.min_longitudinal_offset_m, vehicle.max_longitudinal_offset_m),
    std::max(-vehicle.min_lateral_offset_m, vehicle.max_lateral_offset_m));
  lanelet::BoundingBox2d bounds;
  for (size_t i = first; i <= last; ++i) {
    const auto & p = path.points[i].point.pose.position;
    bounds.extend(lanelet::BasicPoint2d{p.x - radius, p.y - radius});
    bounds.extend(lanelet::BasicPoint2d{p.x + radius, p.y + radius});
  }
  for (const auto & line : map.lineStringLayer.search(bounds)) {
    if (line.attributeOr("type", std::string{}) != "curbstone" ||
        line.attributeOr("source", std::string{}) != "carla_mesh_junction_road_edge_v1") continue;
    for (size_t i = first; i <= last; ++i) {
      const auto & pose = path.points[i].point.pose;
      const auto & p = pose.position;
      const double yaw = tf2::getYaw(pose.orientation);
      const double c = std::cos(yaw), s = std::sin(yaw);
      const auto local = [&](const auto & v) -> XY {
        const double dx = v.x() - p.x, dy = v.y() - p.y;
        return {c * dx + s * dy, -s * dx + c * dy};
      };
      for (size_t j = 1; j < line.size(); ++j) {
        const auto & a = line[j - 1];
        const auto & b = line[j];
        // The survey describes the road surface at the curb with 5 cm height accuracy.
        if (p.z < std::min(a.z(), b.z()) - 0.05 || p.z > std::max(a.z(), b.z()) + 0.05) continue;
        if (boost::geometry::intersects(
              body, boost::geometry::model::segment<XY>{local(a), local(b)})) return line.id();
      }
    }
  }
  return std::nullopt;
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
