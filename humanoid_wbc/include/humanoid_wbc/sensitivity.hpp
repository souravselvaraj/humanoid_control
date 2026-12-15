// First-order sensitivity of a weighted (single-level) WBC solution (D-058; MATHEMATICS §11 "Orientation sensitivity").
// Diagnostics and tests only (allocates): not for the control loop.
//
// The scaled problem is min 1/2 |B z - r|^2 s.t. E z = e, l <= C z <= u. A perturbation that changes only the vectors
// (g = B^T r, e), with H = B^T B, E and C fixed (the base pose with LOCAL base coordinates is one, up to a rotation of
// rows), moves the solution, while the active set A does not change, linearly by the KKT system
//     [H  E^T  C_A^T] [dz ]   [dg]
//     [E   0    0   ] [dnu] = [de]
//     [C_A 0    0   ] [dmu]   [0 ]
// The solution is therefore piecewise affine in the perturbation, with kinks where A changes.
#pragma once

#include "humanoid_wbc/whole_body_controller.hpp"

#include <Eigen/Core>

#include <vector>

namespace hc::wbc {

struct WbcProblemData {  // a copy of one scaled weighted problem and its solution
  Eigen::MatrixXd H, E, C;
  Eigen::VectorXd g, e, l, u, D, z;
  static WbcProblemData capture(const WholeBodyController::ProblemView& p);  // throws unless there is exactly one level
};

// Rows of C at a bound: distance <= tol (1 + |bound|) in the scaled units; +1 upper, -1 lower, 0 inactive.
std::vector<signed char> activeRows(const WbcProblemData& p, double tol = 1e-6);

// dz (scaled variables) for (dg, de) with the active set of p held fixed. `rank` (optional): rank of the constraint
// Jacobian [E; C_A] and its row count, to expose dependent active rows; they are handled by a rank-revealing solve.
Eigen::VectorXd fixedActiveSetSensitivity(const WbcProblemData& p, const Eigen::VectorXd& dg, const Eigen::VectorXd& de,
                                          const std::vector<signed char>& active, int* rank = nullptr, int* rows = nullptr);

}  // namespace hc::wbc
