// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace autoware::path_optimizer::rosa
{
// Local base_link XY, left positive. CARLA 0.9.16 Fuso Rosa only.
// Match the entire profile, not just a vehicle width or a road location.
template<class V>
bool matches(const V & v)
{
  return std::abs(v.wheel_base_m-5.6301014)<1e-5 &&
    std::abs(v.wheel_tread_m-2.61667973)<1e-5 &&
    std::abs(v.front_overhang_m-1.67606342)<1e-5 &&
    std::abs(v.rear_overhang_m-2.96652022)<1e-5 &&
    std::abs(v.left_overhang_m-.78461315)<1e-5 &&
    std::abs(v.right_overhang_m-.63895551)<1e-5 &&
    std::abs(v.vehicle_height_m-4.25284815)<1e-5;
}

// Rear-axle frame, metres. Full-height projection of depth, ray and wheel
// samples. Keep the 1.81 rear envelope and cover both front wheel spheres.
// The left mirror protrudes at x=6.43..6.81, the right at 7.10..7.27.
// Each side has one peak plateau, so square dilation shifts its rising
// edges backward by margin and its falling edges forward by margin.
struct Station
{
  double x, left, right;
};
inline constexpr Station stations[] = {
  {4.8, 1.81, 1.81}, {5.2, 1.96, 1.96}, {6.05, 1.96, 1.96},
  {6.36, 2.10, 1.90}, {6.87, 2.10, 1.90}, {7.12, 1.81, 1.90}};
inline std::pair<double, double> sides(double x)
{
  auto prev = stations[0];
  for (const auto & next : stations) {
    if (x <= next.x) {
      if (x <= prev.x) return {prev.left, -prev.right};
      const double t = (x - prev.x) / (next.x - prev.x);
      return {prev.left + t * (next.left - prev.left),
              -(prev.right + t * (next.right - prev.right))};
    }
    prev = next;
  }
  return {prev.left, -prev.right};
}

template<class V>
std::vector<std::pair<double,double>> outline(const V & v, double margin)
{
  const double rear = -v.rear_overhang_m - margin;
  const double front = v.wheel_base_m + v.front_overhang_m + margin;
  std::vector<std::pair<double, double>> result{{rear, sides(rear).first + margin}};
  for (const auto & s : stations) {
    result.emplace_back(s.x + (s.x <= 6.36 ? -margin : margin), s.left + margin);
  }
  result.emplace_back(front, sides(front).first + margin);
  result.emplace_back(front, sides(front).second - margin);
  for (int i = 3; i >= 0; --i) {
    const auto & s = stations[i];
    result.emplace_back(s.x + (s.x <= 5.2 ? -margin : margin), -s.right - margin);
  }
  result.emplace_back(rear, sides(rear).second - margin);
  return result;
}
}
