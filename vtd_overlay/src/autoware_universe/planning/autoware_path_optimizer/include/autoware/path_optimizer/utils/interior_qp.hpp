// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <Eigen/Core>

#include <optional>

namespace autoware::path_optimizer
{
std::optional<Eigen::VectorXd> solve_full_interior_qp(
  const Eigen::MatrixXd & hessian, const Eigen::VectorXd & gradient,
  const Eigen::MatrixXd & constraints, const Eigen::VectorXd & lower, const Eigen::VectorXd & upper,
  const int max_iterations);
}
