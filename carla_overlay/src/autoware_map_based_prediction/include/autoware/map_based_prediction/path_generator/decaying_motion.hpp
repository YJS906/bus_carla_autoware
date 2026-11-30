// Copyright 2026 selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__MAP_BASED_PREDICTION__PATH_GENERATOR__DECAYING_MOTION_HPP_
#define AUTOWARE__MAP_BASED_PREDICTION__PATH_GENERATOR__DECAYING_MOTION_HPP_

#include <cmath>
#include <stdexcept>

namespace autoware::map_based_prediction
{
// Integrate a(t)=a0*exp(-lambda*t) at the requested sample time. Do not apply
// the full-horizon average velocity at t=0. Braking stops without reversing;
// acceleration reaches the configured limit unless already above that limit.
inline double decayingMotionDistance(
  double velocity, double acceleration, const double time, const double half_life,
  const double speed_limit)
{
  if (!std::isfinite(velocity) || !std::isfinite(acceleration) ||
      !std::isfinite(time) || time < 0.0 || !std::isfinite(half_life) || half_life <= 0.0 ||
      !std::isfinite(speed_limit) || speed_limit <= 0.0) {
    throw std::invalid_argument("Invalid decaying motion parameters");
  }
  const double sign = velocity < 0.0 ? -1.0 : 1.0;
  velocity *= sign;
  acceleration *= sign;
  if (time == 0.0 || (velocity == 0.0 && acceleration <= 0.0)) return 0.0;
  if (std::abs(acceleration) < 1e-8) return sign * velocity * time;
  const double lambda = std::log(2.0) / half_life;
  const auto distance = [&](const double t) {
    return velocity * t + acceleration / (lambda * lambda) *
      (lambda * t + std::expm1(-lambda * t));
  };
  const double terminal_velocity = velocity - acceleration / lambda * std::expm1(-lambda * time);
  if (terminal_velocity < 0.0) {
    const double stop_time = -std::log1p(velocity * lambda / acceleration) / lambda;
    return sign * distance(stop_time);
  }
  if (acceleration > 0.0 && velocity <= speed_limit && terminal_velocity > speed_limit) {
    const double limit_time = -std::log1p(-(speed_limit - velocity) * lambda / acceleration) / lambda;
    return sign * (distance(limit_time) + speed_limit * (time - limit_time));
  }
  return sign * distance(time);
}
}  // namespace autoware::map_based_prediction
#endif  // AUTOWARE__MAP_BASED_PREDICTION__PATH_GENERATOR__DECAYING_MOTION_HPP_
