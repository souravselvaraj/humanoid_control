// Test/benchmark support: structural transformations of an ocp::OcpQp used in the M1 performance
// investigation to compare like with like.
//   stripRows          - copy without rows that are fully masked (dimensions change per stage), and
//                        optionally without inequalities and/or equalities.
//   projectEqualities  - OCS2-style elimination of input-dependent equalities by null-space projection:
//                        per stage, D_e^T = [Q1 Q2][R; 0] (QR), u = P w + K x + k with P = Q2,
//                        K = -Q1 R^-T C_e, k = Q1 R^-T e. Box rows on u become general rows.
//                        Requires full row rank of the stage's equality rows (D_e).
#pragma once

#include "humanoid_optimization/ocp/ocp_qp.hpp"

#include <vector>

namespace hc::test {

struct StripOptions {
  bool keep_inequalities = true;
  bool keep_equalities = true;
};
ocp::OcpQp stripRows(const ocp::OcpQp& qp, const StripOptions& options);

struct ProjectedQp {
  ocp::OcpQp qp;
  std::vector<Eigen::MatrixXd> P, K;
  std::vector<Eigen::VectorXd> k;
};
ProjectedQp projectEqualities(const ocp::OcpQp& qp);
// u_k = P_k w_k + K_k x_k + k_k (x copied); multipliers are not recovered.
void recoverPrimal(const ProjectedQp& projected, const ocp::OcpQpSolution& reduced, ocp::OcpQpSolution& full);

}  // namespace hc::test
