// SPDX-License-Identifier: Apache-2.0
#include "autoware/path_optimizer/utils/interior_qp.hpp"

#include <piqp/piqp.hpp>

#include <algorithm>
#include <limits>
#include <vector>

namespace autoware::path_optimizer
{
std::optional<Eigen::VectorXd> solve_full_interior_qp(
  const Eigen::MatrixXd & hessian, const Eigen::VectorXd & gradient,
  const Eigen::MatrixXd & constraints, const Eigen::VectorXd & lower, const Eigen::VectorXd & upper,
  const int max_iterations)
{
  using Sparse = Eigen::SparseMatrix<double>;
  using Entry = Eigen::Triplet<double>;
  std::vector<Entry> equality_entries, inequality_entries;
  std::vector<double> rhs, lower_inequalities, upper_inequalities;
  const double infinity = std::numeric_limits<double>::infinity();

  for (Eigen::Index row = 0; row < constraints.rows(); ++row) {
    const bool equality = lower[row] == upper[row];
    const auto index = equality ? rhs.size() : lower_inequalities.size();
    if (equality) {
      rhs.push_back(lower[row]);
    } else {
      // OSQP uses 1e30 for an unbounded side. Audit the original finite bounds after solving.
      lower_inequalities.push_back(lower[row] <= -1e30 ? -infinity : lower[row]);
      upper_inequalities.push_back(upper[row] >= 1e30 ? infinity : upper[row]);
    }
    auto & entries = equality ? equality_entries : inequality_entries;
    for (Eigen::Index col = 0; col < constraints.cols(); ++col) {
      const double value = constraints(row, col);
      if (value != 0.0) entries.emplace_back(index, col, value);
    }
  }
  Sparse equalities(rhs.size(), constraints.cols());
  Sparse inequalities(lower_inequalities.size(), constraints.cols());
  equalities.setFromTriplets(equality_entries.begin(), equality_entries.end());
  inequalities.setFromTriplets(inequality_entries.begin(), inequality_entries.end());
  const Eigen::MatrixXd triangle = hessian.triangularView<Eigen::Upper>();
  const Sparse quadratic = triangle.sparseView(0.0);
  const Eigen::Map<const Eigen::VectorXd> b(rhs.data(), rhs.size());
  const Eigen::Map<const Eigen::VectorXd> lo(lower_inequalities.data(), lower_inequalities.size());
  const Eigen::Map<const Eigen::VectorXd> hi(upper_inequalities.data(), upper_inequalities.size());

  piqp::SparseSolver<double> solver;
  solver.settings().max_iter = std::min<int>(solver.settings().max_iter, std::max(1, max_iterations));
  solver.setup(quadratic, gradient, equalities, b, inequalities, lo, hi);
  if (solver.solve() != piqp::PIQP_SOLVED) return std::nullopt;
  const auto & x = solver.result().x;
  const Eigen::VectorXd projected = constraints * x;
  if (!x.allFinite() || !projected.allFinite() || (lower - projected).maxCoeff() > 1e-7 ||
      (projected - upper).maxCoeff() > 1e-7) return std::nullopt;
  return x;
}
}  // namespace autoware::path_optimizer
