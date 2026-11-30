// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__MEASURED_CURB_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__MEASURED_CURB_HPP_

#include <autoware/vehicle_info_utils/vehicle_info.hpp>
#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>
#include <lanelet2_core/LaneletMap.h>

#include <cstddef>
#include <optional>

namespace autoware::behavior_path_planner::utils::lane_change
{
// Additional geometry admission check for newly proposed maneuvers on the surveyed CARLA map.
std::optional<lanelet::Id> crossed_measured_curb(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  size_t first, size_t last, const lanelet::LaneletMap & map,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle);
}  // namespace autoware::behavior_path_planner::utils::lane_change
#endif
