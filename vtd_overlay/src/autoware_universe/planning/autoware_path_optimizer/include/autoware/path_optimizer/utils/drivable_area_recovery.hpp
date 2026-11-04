// Copyright 2026 selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__PATH_OPTIMIZER__UTILS__DRIVABLE_AREA_RECOVERY_HPP_
#define AUTOWARE__PATH_OPTIMIZER__UTILS__DRIVABLE_AREA_RECOVERY_HPP_

#include <cmath>
#include <optional>

namespace autoware::path_optimizer
{
// Once a boundary violation has brought the vehicle to rest, require a
// continuous clear interval before releasing it. A short-lived clear prediction
// must not repeatedly launch the bus into the next boundary-stop cycle.
// This only adds a stationary hold; active boundary violations retain their
// original stop target and all original checks.
class BoundaryClearanceConfirmation
{
public:
  bool update(double now, bool near_violation, bool stopped_at_boundary)
  {
    if (!std::isfinite(now)) {
      clear_since_.reset();
      return armed_ && !near_violation;
    }
    if (last_ && (now < *last_ || now - *last_ > 1.0)) clear_since_.reset();
    last_ = now;
    armed_ = armed_ || stopped_at_boundary;
    if (!armed_) return false;
    if (near_violation) {
      clear_since_.reset();
      return false;
    }
    if (!clear_since_) clear_since_ = now;
    if (now - *clear_since_ >= 3.0) {
      armed_ = false;
      clear_since_.reset();
      return false;
    }
    return true;
  }

  void reset() { armed_ = false; last_.reset(); clear_since_.reset(); }

private:
  bool armed_{false};
  std::optional<double> last_;
  std::optional<double> clear_since_;
};

// Clearance confirmation only continues a stopped command; unlike cold
// reoptimization it does not need a one-second stationary interval. Keep it
// separate so brief genuine stops cannot launch between boundary updates.
inline bool isStoppedForBoundaryConfirmation(double planar_speed, double yaw_rate)
{
  return std::isfinite(planar_speed) && std::isfinite(yaw_rate) &&
         std::abs(planar_speed) <= 0.05 && std::abs(yaw_rate) <= 0.01;
}

// A single low longitudinal-speed sample can occur between braking and
// creeping, while the body is still translating sideways or rotating.
class SettledStopState
{
public:
  bool update(double now, double planar_speed, double yaw_rate)
  {
    if (!std::isfinite(now) || !std::isfinite(planar_speed) || !std::isfinite(yaw_rate)) {
      reset();
      return false;
    }
    if (have_last_ && (now < last_ || now - last_ > 1.0)) reset();
    last_ = now;
    have_last_ = true;
    if (std::abs(planar_speed) > 0.01 || std::abs(yaw_rate) > 0.01) {
      tracking_ = false;
      return false;
    }
    if (!tracking_) since_ = now;
    tracking_ = true;
    return now - since_ >= 1.0;
  }

  void reset() { have_last_ = false; tracking_ = false; }

private:
  double since_{0.0};
  double last_{0.0};
  bool have_last_{false};
  bool tracking_{false};
};

// One cold optimization per continuous boundary-stop episode. A successful cycle alone must
// not cause repeated resets if the boundary decision flickers. All times are ROS time.
class DrivableAreaRecoveryState
{
public:
  bool update(double now, bool outside, bool eligible)
  {
    if (!std::isfinite(now)) {
      reset();
      return false;
    }
    if (have_last_ && (now < last_ || now - last_ > 1.0)) reset();
    last_ = now;
    have_last_ = true;
    if (!outside) {
      if (!have_clear_since_) clear_since_ = now;
      have_clear_since_ = true;
      if (now - clear_since_ >= 1.0) retried_ = false;
      return false;
    }
    have_clear_since_ = false;
    if (!eligible || retried_) return false;
    retried_ = true;
    return true;
  }

  void reset()
  {
    have_last_ = false;
    have_clear_since_ = false;
    retried_ = false;
  }

private:
  double last_{0.0};
  double clear_since_{0.0};
  bool have_last_{false};
  bool have_clear_since_{false};
  bool retried_{false};
};
}  // namespace autoware::path_optimizer
#endif
