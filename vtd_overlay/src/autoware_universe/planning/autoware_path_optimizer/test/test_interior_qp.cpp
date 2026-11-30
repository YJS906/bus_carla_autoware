// SPDX-License-Identifier: Apache-2.0
#include "autoware/path_optimizer/utils/interior_qp.hpp"

#include <gtest/gtest.h>

namespace autoware::path_optimizer
{
TEST(InteriorQP, RetainsEqualitiesAndOneSidedBounds)
{
  const Eigen::Matrix2d hessian = Eigen::Matrix2d::Identity();
  const Eigen::Vector2d gradient(-4., 0.);
  Eigen::Matrix<double, 3, 2> constraints;
  constraints << 1., 1., 1., 0., 0., 1.;
  const Eigen::Vector3d lower(3., -1e30, 0.), upper(3., 2., 1e30);
  const auto result = solve_full_interior_qp(hessian, gradient, constraints, lower, upper, 100);
  ASSERT_TRUE(result);
  EXPECT_NEAR((*result)[0], 2., 1e-6);
  EXPECT_NEAR((*result)[1], 1., 1e-6);
}

TEST(InteriorQP, RejectsConflictingFullBodyConstraints)
{
  const Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(1, 1);
  const Eigen::VectorXd gradient = Eigen::VectorXd::Zero(1);
  const Eigen::MatrixXd constraints = Eigen::MatrixXd::Ones(2, 1);
  const Eigen::Vector2d lower(2., -1e30), upper(1e30, 1.);
  EXPECT_FALSE(solve_full_interior_qp(hessian, gradient, constraints, lower, upper, 100));
}
}
