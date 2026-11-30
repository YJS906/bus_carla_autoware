// Offline numerical diagnostic using the deployed OSQP interface and exact QP.
// Changes solver initialization only; never changes objective, constraints or tolerances.
#include <autoware/osqp_interface/osqp_interface.hpp>
#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

std::vector<std::vector<double>> read(const std::string & file)
{
  std::ifstream input(file);
  if (!input) throw std::runtime_error("Cannot read " + file);
  std::string line;
  std::getline(input, line);
  std::vector<std::vector<double>> rows;
  while (std::getline(input, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream stream(line);
    std::vector<double> row;
    double value;
    while (stream >> value) row.push_back(value);
    rows.push_back(row);
  }
  return rows;
}

int main(int argc, char ** argv)
{
  if (argc < 2 || argc > 4) throw std::runtime_error("Usage: replay_bus_slow_qp CAPTURE_PREFIX [zero-seed|diagonal-seed] [ORIGINAL_AUDIT_PREFIX]");
  const bool use_seed = argc >= 3 && std::string(argv[2]) == "diagonal-seed";
  if (argc >= 3 && !use_seed && std::string(argv[2]) != "zero-seed") throw std::runtime_error("Unknown seed mode");
  const std::string prefix(argv[1]);
  const auto metadata = read(prefix + "-metadata.csv").at(0);
  const int n = metadata.at(0), m = metadata.at(1);
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n, n), A = Eigen::MatrixXd::Zero(m, n);
  for (const auto & r : read(prefix + "-hessian.csv")) {
    const auto i = static_cast<Eigen::Index>(r.at(0));
    const auto j = static_cast<Eigen::Index>(r.at(1));
    H(i, j) = r.at(2);
    H(j, i) = r.at(2);
  }
  for (const auto & r : read(prefix + "-linear.csv")) {
    A(static_cast<Eigen::Index>(r.at(0)), static_cast<Eigen::Index>(r.at(1))) = r.at(2);
  }
  std::vector<double> q(n), lower(m), upper(m);
  const auto gradients = read(prefix + "-gradient.csv"), bounds = read(prefix + "-bounds.csv");
  if (gradients.size() != static_cast<size_t>(n) || bounds.size() != static_cast<size_t>(m)) {
    throw std::runtime_error("Incomplete capture");
  }
  for (const auto & r : gradients) q.at(r.at(0)) = r.at(1);
  for (const auto & r : bounds) { lower.at(r.at(0)) = r.at(1); upper.at(r.at(0)) = r.at(2); }
  Eigen::MatrixXd audit_A = A;
  auto audit_lower = lower, audit_upper = upper;
  if (argc == 4) {
    const std::string original(argv[3]);
    const auto meta = read(original + "-metadata.csv").at(0);
    if (static_cast<int>(meta.at(0)) != n) throw std::runtime_error("Audit variable count mismatch");
    const int audit_m = meta.at(1);
    audit_A = Eigen::MatrixXd::Zero(audit_m, n);
    audit_lower.resize(audit_m); audit_upper.resize(audit_m);
    for (const auto & r : read(original + "-linear.csv")) {
      audit_A(static_cast<Eigen::Index>(r.at(0)), static_cast<Eigen::Index>(r.at(1))) = r.at(2);
    }
    for (const auto & r : read(original + "-bounds.csv")) {
      audit_lower.at(r.at(0)) = r.at(1); audit_upper.at(r.at(0)) = r.at(2);
    }
  }
  const auto P = autoware::osqp_interface::calCSCMatrixTrapezoidal(H);
  const auto C = autoware::osqp_interface::calCSCMatrix(A);
  std::vector<double> seed(n, 0.0);
  if (use_seed) {
    // Numerical starting guess only. The unchanged QP still determines the
    // result and all residuals are measured against the original constraints.
    for (int i = 0; i < n; ++i) {
      if (H(i,i) > 0.0 && std::isfinite(-q[i]/H(i,i))) seed[i] = -q[i]/H(i,i);
    }
    for (int row = 0; row < m; ++row) {
      int column = -1;
      for (int col = 0; col < n; ++col) {
        if (A(row,col) == 0.0) continue;
        if (column != -1) { column = -2; break; }
        column = col;
      }
      if (column >= 0) {
        const double a = lower[row]/A(row,column), b = upper[row]/A(row,column);
        seed[column] = std::clamp(seed[column], std::min(a,b), std::max(a,b));
      }
    }
  }
  std::cout << std::setprecision(17)
            << "rho,interval,alpha,status,iterations,solve_ms,objective,max_constraint_violation\n";
  for (double rho : {10., 0.1, 1., 100., 1000.}) {
    for (int interval : {50, 25, 100}) {
      for (double alpha : {1.6, 1.3, 1.8, 1.9}) {
        autoware::osqp_interface::OSQPInterface solver(1e-3);
        solver.updateRhoInterval(interval);
        solver.updateRho(rho);
        solver.updateAlpha(alpha);
        if (solver.initializeProblem(P, C, q, lower, upper) != 0) {
          throw std::runtime_error("QP initialization failed");
        }
        solver.updateMaxIter(20000);
        if (use_seed && !solver.setPrimalVariables(seed)) {
          throw std::runtime_error("Solver rejected initial primal guess");
        }
        const auto start = std::chrono::steady_clock::now();
        const auto result = solver.optimize();
        const double ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start).count();
        const Eigen::Map<const Eigen::VectorXd> x(result.primal_solution.data(), n);
        const auto ax = (audit_A * x).eval();
        double violation = 0.;
        for (int i = 0; i < audit_A.rows(); ++i) violation = std::max({violation, audit_lower[i]-ax[i], ax[i]-audit_upper[i]});
        const Eigen::Map<const Eigen::VectorXd> gradient(q.data(), n);
        const double objective = .5 * x.dot(H * x) + gradient.dot(x);
        std::cout << rho << ',' << interval << ',' << alpha << ',' << result.solution_status
                  << ',' << result.iteration_status << ',' << ms << ',' << objective
                  << ',' << violation << std::endl;
      }
    }
  }
}
