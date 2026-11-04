#ifndef AUTOWARE__PATH_OPTIMIZER__UTILS__OSQP_SPARSITY_HPP_
#define AUTOWARE__PATH_OPTIMIZER__UTILS__OSQP_SPARSITY_HPP_

#include <autoware/osqp_interface/csc_matrix_conv.hpp>

#include <limits>

namespace autoware::path_optimizer
{
// Preserve structural zeros when coefficients cross zero. OSQP can then reuse
// its workspace without changing the numerical objective or constraints.
// The caller must also check the matrix dimensions before using old structure.
inline autoware::osqp_interface::CSC_Matrix retainSparseStructure(
  const autoware::osqp_interface::CSC_Matrix & current,
  const autoware::osqp_interface::CSC_Matrix & previous)
{
  if (current.m_col_idxs.size() != previous.m_col_idxs.size()) return current;
  autoware::osqp_interface::CSC_Matrix result;
  result.m_col_idxs.push_back(0);
  for (size_t col = 1; col < current.m_col_idxs.size(); ++col) {
    auto a = current.m_col_idxs[col - 1];
    auto b = previous.m_col_idxs[col - 1];
    while (a < current.m_col_idxs[col] || b < previous.m_col_idxs[col]) {
      const auto ar = a < current.m_col_idxs[col]
        ? current.m_row_idxs[a] : std::numeric_limits<c_int>::max();
      const auto br = b < previous.m_col_idxs[col]
        ? previous.m_row_idxs[b] : std::numeric_limits<c_int>::max();
      if (ar <= br) {
        result.m_row_idxs.push_back(ar);
        result.m_vals.push_back(current.m_vals[a++]);
        if (ar == br) ++b;
      } else {
        result.m_row_idxs.push_back(br);
        result.m_vals.push_back(0.0);
        ++b;
      }
    }
    result.m_col_idxs.push_back(static_cast<c_int>(result.m_vals.size()));
  }
  return result;
}
}  // namespace autoware::path_optimizer
#endif
