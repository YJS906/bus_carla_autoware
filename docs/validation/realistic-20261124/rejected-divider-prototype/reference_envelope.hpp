// Copyright 2026 Autoware contributors
// Licensed under the Apache License, Version 2.0.
#ifndef AUTOWARE__BEHAVIOR_PATH_PLANNER_COMMON__REFERENCE_ENVELOPE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_PLANNER_COMMON__REFERENCE_ENVELOPE_HPP_

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/types.hpp"

namespace autoware::behavior_path_planner::drivable_area_expansion
{
// A clipped reference path may end before the published corridor. Connect its
// ends to the corridor's cap midpoints only if both resulting halves are valid.
// This divider is for geometry overlays only, never a vehicle trajectory.
std::vector<Pose> reference_divider_with_caps(
  const std::vector<Pose> & path, const std::vector<Point> & left,
  const std::vector<Point> & right);

// Restore only reference-footprint space proven to be inside the unchanged road
// corridor and outside every buffered object prediction. Candidate footprints
// may include the current ego envelope; none bypasses road/object clipping.
// Failure leaves the published boundary unchanged.
bool preserve_free_reference_envelope(
  std::vector<Point> & bound, const std::vector<Point> & road_bound,
  const std::vector<Pose> & path, const MultiPolygon2d & reference_footprints,
  const MultiPolygon2d & object_footprints);
}  // namespace autoware::behavior_path_planner::drivable_area_expansion

#endif
