#pragma once
// Isolated diagnostic prototype. Exact implication; no clearance relaxation.
#include <boost/multiprecision/cpp_int.hpp>
#include <Eigen/Core>
#include <array>
#include <cmath>
#include <map>
#include <vector>
namespace autoware::path_optimizer::exact_redundancy {
using Q = boost::multiprecision::cpp_rational;
struct HalfPlane { double x, y, b; };

inline bool proves(const HalfPlane & t, const std::vector<HalfPlane> & others)
{
  const Q x(t.x), y(t.y), b(t.b);
  for (const auto & u : others) {
    if (u.x == 0.) continue;
    // Cheap rejection only: exact proof below remains authoritative.
    const double lf = t.x / u.x;
    if (!std::isfinite(lf) || lf < 0. || t.x * u.y != t.y * u.x ||
        !(lf * u.b <= t.b)) continue;
    const Q l = x / Q(u.x);
    if (l >= 0 && l * Q(u.y) == y && l * Q(u.b) <= b) return true;
  }
  for (size_t i = 0; i < others.size(); ++i) {
    const auto & u = others[i];
    for (size_t j = i + 1; j < others.size(); ++j) {
      const auto & v = others[j];
      const double d = u.x * v.y - u.y * v.x;
      if (!std::isfinite(d) || d == 0.) continue;
      const double lf = (t.x * v.y - t.y * v.x) / d;
      const double mf = (u.x * t.y - u.y * t.x) / d;
      if (!std::isfinite(lf) || !std::isfinite(mf) || lf < 0. || mf < 0. ||
          !(lf * u.b + mf * v.b <= t.b)) continue;
      // Screening may miss an implication, but cannot authorize removal.
      const Q det = Q(u.x) * Q(v.y) - Q(u.y) * Q(v.x);
      if (det == 0) continue;
      const Q l = (x * Q(v.y) - y * Q(v.x)) / det;
      const Q m = (Q(u.x) * y - Q(u.y) * x) / det;
      if (l >= 0 && m >= 0 && l * Q(u.b) + m * Q(v.b) <= b) return true;
    }
  }
  return false;
}


inline std::vector<int> retainedRows(
  const Eigen::MatrixXd & a, const std::vector<double> & lower,
  const std::vector<double> & upper)
{
  std::map<std::array<int, 2>, std::vector<int>> groups;
  std::vector<bool> kept(a.rows(), true);
  for (int r = 0; r < a.rows(); ++r) {
    std::array<int, 2> cols{};
    int count = 0;
    for (int c = 0; c < a.cols(); ++c) if (a(r,c) != 0.) {
      if (!std::isfinite(a(r,c)) || count == 2) { count = 3; break; }
      cols[count++] = c;
    }
    if (count == 2 && std::isfinite(lower[r]) && std::isfinite(upper[r]))
      groups[cols].push_back(r);
  }
  for (const auto & [columns, ids] : groups) {
    const auto plane = [&](int id, bool high) {
      const double sign = high ? 1. : -1.;
      return HalfPlane{sign*a(id,columns[0]), sign*a(id,columns[1]),
                       high ? upper[id] : -lower[id]};
    };
    for (int id : ids) {
      std::vector<HalfPlane> others;
      for (int j : ids) if (j != id && kept[j]) {
        others.push_back(plane(j,false));
        others.push_back(plane(j,true));
      }
      if (proves(plane(id,false),others) && proves(plane(id,true),others)) kept[id]=false;
    }
  }
  std::vector<int> rows;
  for (int i=0; i<a.rows(); ++i) if (kept[i]) rows.push_back(i);
  return rows;
}
}  // namespace autoware::path_optimizer::exact_redundancy
