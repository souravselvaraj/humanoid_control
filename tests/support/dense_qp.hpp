// Test support: dense reformulation of an ocp::OcpQp for independent solvers (ProxQP).
// Variables z = [x_0, u_0, x_1, u_1, ..., x_N]; x_0 is an explicit variable with an equality.
// Equality rows (both sides active, lb == ub) go to the equality block; inactive sides get +-1e20.
#pragma once

#include "humanoid_optimization/ocp/ocp_qp.hpp"

#include <Eigen/Dense>
#include <vector>

namespace hc::test {

struct DenseQp {
  Eigen::MatrixXd H, A, C;
  Eigen::VectorXd g, b, l, u;
  std::vector<int> x_offset, u_offset;  // per stage
  int nz = 0;
};

DenseQp toDense(const ocp::OcpQp& qp);
// Primal trajectory (x, u) from a dense solution vector.
void fromDense(const DenseQp& dense, const Eigen::VectorXd& z, ocp::OcpQpSolution& sol);
// Objective 1/2 z'Hz + g'z of the dense problem.
double denseObjective(const DenseQp& dense, const Eigen::VectorXd& z);

}  // namespace hc::test
