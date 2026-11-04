#include "autoware/path_optimizer/utils/osqp_sparsity.hpp"

#include <gtest/gtest.h>

#include <random>

using autoware::osqp_interface::calCSCMatrix;
using autoware::osqp_interface::CSC_Matrix;
using autoware::path_optimizer::retainSparseStructure;

namespace
{
Eigen::MatrixXd dense(const CSC_Matrix & matrix, int rows, int cols)
{
  auto result = Eigen::MatrixXd::Zero(rows, cols).eval();
  for (int col = 0; col < cols; ++col) {
    for (auto i = matrix.m_col_idxs[col]; i < matrix.m_col_idxs[col + 1]; ++i) {
      result(matrix.m_row_idxs[i], col) = matrix.m_vals[i];
    }
  }
  return result;
}
}

TEST(OsqpSparsity, RetainsZeroCoefficientsWithoutChangingTheProblem)
{
  Eigen::MatrixXd a = Eigen::MatrixXd::Zero(4, 3);
  a(1, 0) = 2.0;
  a(3, 1) = -4.0;
  const auto previous = calCSCMatrix(a);
  a(1, 0) = 0.0;
  a(0, 1) = 7.0;
  auto retained = retainSparseStructure(calCSCMatrix(a), previous);
  EXPECT_EQ(retained.m_vals.size(), 3U);
  EXPECT_TRUE(dense(retained, 4, 3).isApprox(a, 0.0));
  a.setZero();
  const auto zero = retainSparseStructure(calCSCMatrix(a), retained);
  EXPECT_EQ(zero.m_col_idxs, retained.m_col_idxs);
  EXPECT_EQ(zero.m_row_idxs, retained.m_row_idxs);
  EXPECT_TRUE(dense(zero, 4, 3).isZero(0.0));
}

TEST(OsqpSparsity, PreservesEveryCoefficientAcrossChangingRandomPatterns)
{
  std::mt19937 random(20261103);
  CSC_Matrix previous;
  for (int iteration = 0; iteration < 100; ++iteration) {
    Eigen::MatrixXd a = Eigen::MatrixXd::Zero(17, 23);
    for (int row = 0; row < a.rows(); ++row) {
      for (int col = 0; col < a.cols(); ++col) {
        if (random() % 5 == 0) a(row, col) = static_cast<int>(random() % 101) - 50;
      }
    }
    const auto current = retainSparseStructure(calCSCMatrix(a), previous);
    EXPECT_TRUE(dense(current, 17, 23).isApprox(a, 0.0));
    EXPECT_GE(current.m_vals.size(), previous.m_vals.size());
    previous = current;
  }
}

TEST(OsqpSparsity, DoesNotReuseStructureWithDifferentColumnCount)
{
  const auto previous = calCSCMatrix(Eigen::MatrixXd::Identity(4, 4));
  const auto current = calCSCMatrix(Eigen::MatrixXd::Identity(2, 2));
  const auto result = retainSparseStructure(current, previous);
  EXPECT_EQ(result.m_col_idxs, current.m_col_idxs);
  EXPECT_EQ(result.m_row_idxs, current.m_row_idxs);
  EXPECT_EQ(result.m_vals, current.m_vals);
}
