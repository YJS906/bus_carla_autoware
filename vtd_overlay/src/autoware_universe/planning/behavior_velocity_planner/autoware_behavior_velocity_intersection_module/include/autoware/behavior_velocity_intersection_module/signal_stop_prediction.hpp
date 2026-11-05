// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__BEHAVIOR_VELOCITY_INTERSECTION_MODULE__SIGNAL_STOP_PREDICTION_HPP_
#define AUTOWARE__BEHAVIOR_VELOCITY_INTERSECTION_MODULE__SIGNAL_STOP_PREDICTION_HPP_

#include <autoware/behavior_velocity_planner_common/utilization/util.hpp>
#include <rclcpp/time.hpp>
#include <cmath>

namespace autoware::behavior_velocity_planner::signal_stop_prediction
{
inline bool fresh_circle_color(
  const TrafficSignalStamped & signal, const rclcpp::Time & now, const uint8_t color)
{
  using Element = autoware_perception_msgs::msg::TrafficLightElement;
  const auto age_ns = now.nanoseconds() -
    rclcpp::Time(signal.stamp, now.get_clock_type()).nanoseconds();
  if (age_ns < 0 || age_ns > 500000000 || signal.signal.elements.empty()) return false;
  // Mixed/arrow/unknown indications cannot establish a stopped conflicting approach.
  for (const auto & element : signal.signal.elements) {
    if (element.shape != Element::CIRCLE || element.color != color ||
        element.status != Element::SOLID_ON || !std::isfinite(element.confidence) ||
        element.confidence < 0.99) return false;
  }
  return true;
}
}  // namespace autoware::behavior_velocity_planner::signal_stop_prediction
#endif
