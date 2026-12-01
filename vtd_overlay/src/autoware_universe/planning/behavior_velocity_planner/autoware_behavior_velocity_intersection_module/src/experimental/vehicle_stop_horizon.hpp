#pragma once

#include <algorithm>
#include <cmath>

namespace autoware::behavior_velocity_planner::experimental
{
// This window governs immediate intersection stop requests for motor vehicles only.
// Reserve one prediction update and enough time to ramp up braking and stop.
inline bool can_defer_vehicle_passage(
  double entry, double age, double window, double speed, double decel, double jerk, double delay)
{
  if (!(window > 0 && age >= 0 && age <= 0.5 && decel < 0 && jerk < 0 && delay >= 0) ||
      !std::isfinite(entry) || !std::isfinite(speed)) {
    return false;
  }
  const double stop_time = std::abs(speed / decel) + decel / jerk + delay + 0.5;
  return entry - age > std::max(window, stop_time);
}
}  // namespace autoware::behavior_velocity_planner::experimental
