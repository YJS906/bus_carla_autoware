// Copyright 2026 Autoware contributors
// Licensed under the Apache License, Version 2.0.
#ifndef AUTOWARE__BEHAVIOR_VELOCITY_CROSSWALK_MODULE__CLEARED_CROSSWALK_HPP_
#define AUTOWARE__BEHAVIOR_VELOCITY_CROSSWALK_MODULE__CLEARED_CROSSWALK_HPP_

#include <boost/geometry/algorithms/disjoint.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <cmath>

namespace autoware::behavior_velocity_planner
{
// This only retires obstruction-prevention decisions for a crossing already
// cleared by the complete vehicle. It does not change pedestrian yielding.
template<class BodyPolygon, class CrossingPolygon, class Project>
bool hasFullyClearedCrosswalk(
  const BodyPolygon & body, const CrossingPolygon & crossing,
  const double exit_s, const Project & project)
{
  if (!std::isfinite(exit_s) || body.outer().empty() ||
      !boost::geometry::is_valid(body) || !boost::geometry::is_valid(crossing) ||
      !boost::geometry::disjoint(body, crossing)) {
    return false;
  }
  for (const auto & corner : body.outer()) {
    const double s = project(corner);
    if (!std::isfinite(s) || s <= exit_s) return false;
  }
  return true;
}
}  // namespace autoware::behavior_velocity_planner
#endif
