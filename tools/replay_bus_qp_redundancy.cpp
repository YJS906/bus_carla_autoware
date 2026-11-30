// Offline prototype: exact binary-rational implication, no tolerance relaxation.
// Not linked into the running planner. CSV output lists retained original rows.
#include <boost/multiprecision/cpp_int.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using Q = boost::multiprecision::cpp_rational;
struct HalfPlane { double x, y, b; };

bool proves(const HalfPlane & t, const std::vector<HalfPlane> & others)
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

std::vector<std::vector<double>> read(const std::string & name)
{
  std::ifstream f(name);
  if (!f) throw std::runtime_error("Cannot read " + name);
  std::string line;
  std::getline(f, line);
  std::vector<std::vector<double>> rows;
  while (std::getline(f, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream in(line);
    std::vector<double> row;
    double value;
    while (in >> value) {
      if (!std::isfinite(value)) throw std::runtime_error("Nonfinite capture");
      row.push_back(value);
    }
    rows.push_back(row);
  }
  return rows;
}

int main(int argc, char ** argv)
{
  // Confirm conversion preserves IEEE double, rather than decimal rounding.
  if (Q(0.1) != Q(3602879701896397LL) / Q(36028797018963968LL))
    throw std::runtime_error("Inexact binary conversion");
  if (argc == 2 && std::string(argv[1]) == "--self-test") {
    const std::vector<HalfPlane> box{{1, 1, 2}, {1, -1, 2}};
    if (!proves({2, 0, 4}, box) || proves({2, 0, std::nextafter(4., 0.)}, box) ||
        proves({-2, 0, 4}, box) || proves({2, 0, 4}, {}))
      throw std::runtime_error("Implication test failed");
    std::cout << "binary conversion, implication, one-ULP rejection, sign and empty tests passed\n";
    return 0;
  }
  if (argc != 2) throw std::runtime_error("Usage: replay_bus_qp_redundancy PREFIX|--self-test");
  const std::string prefix(argv[1]);
  std::map<int, std::map<int, double>> matrix;
  std::map<int, std::array<double, 2>> bounds;
  for (const auto & r : read(prefix + "-linear.csv"))
    if (r.at(2) != 0.) matrix[int(r.at(0))][int(r.at(1))] = r.at(2);
  for (const auto & r : read(prefix + "-bounds.csv"))
    bounds[int(r.at(0))] = {r.at(1), r.at(2)};
  const auto start = std::chrono::steady_clock::now();
  std::map<std::array<int, 2>, std::vector<int>> groups;
  std::map<int, bool> kept;
  for (const auto & [id, bound] : bounds) kept[id] = true;
  for (const auto & [id, row] : matrix) {
    if (row.size() == 2) groups[{row.begin()->first, row.rbegin()->first}].push_back(id);
  }
  for (const auto & [columns, ids] : groups) {
    const auto plane = [&](int id, bool upper) {
      const double sign = upper ? 1. : -1.;
      return HalfPlane{sign * matrix.at(id).at(columns[0]),
                       sign * matrix.at(id).at(columns[1]),
                       sign * bounds.at(id)[upper ? 1 : 0]};
    };
    for (int id : ids) {
      std::vector<HalfPlane> others;
      for (int j : ids) if (j != id && kept.at(j)) {
        others.push_back(plane(j, false));
        others.push_back(plane(j, true));
      }
      // Both sides must follow from currently retained rows. Sequential
      // removal preserves the feasible set by induction; no circular proof.
      if (proves(plane(id, false), others) && proves(plane(id, true), others)) kept[id] = false;
    }
  }
  const double ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - start).count();
  size_t retained = 0;
  std::cout << "row\n";
  for (const auto & [id, keep] : kept) if (keep) { std::cout << id << '\n'; ++retained; }
  std::cerr << "rows=" << bounds.size() << " kept=" << retained << " presolve_ms=" << ms << '\n';
}
