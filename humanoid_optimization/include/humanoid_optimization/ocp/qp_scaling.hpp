// Structure-preserving scaling of an OCP-QP (docs/MATHEMATICS.md §7): diagonal, stage-wise variable
// factors, general-row factors and a cost factor from a modified Ruiz equilibration of the current QP
// data. The scaled QP has the same dimensions, indices and masks; unscale() maps its solution (primal,
// dynamics, row and soft-slack multipliers) back exactly, so acceptance is judged in original units.
// No heap allocation after construction.
#pragma once

#include "humanoid_optimization/ocp/ocp_qp.hpp"

#include <vector>

namespace hc::ocp {

struct ScalingSettings {
  int iterations = 10;       // Ruiz iterations (0: cost scaling only)
  double min_factor = 1e-4;  // clamp of every cumulative factor (variables, rows, cost)
  double max_factor = 1e4;
  bool cost_scaling = true;
};

struct ScalingInfo {
  double cost_factor = 1.0;
  double min_variable_factor = 1.0, max_variable_factor = 1.0;
  double min_row_factor = 1.0, max_row_factor = 1.0;
};

class QpScaling {
 public:
  explicit QpScaling(const std::vector<StageDims>& dims);

  // Computes factors from `qp` and writes the scaled QP (accessible through scaled()).
  ScalingInfo compute(const OcpQp& qp, const ScalingSettings& settings);
  const OcpQp& scaled() const { return scaled_; }

  // Primal guess (x, u, soft slacks) of the original QP -> scaled QP.
  void scaleWarmStart(const OcpQpSolution& original, OcpQpSolution& scaled) const;
  // Solution of the scaled QP -> original QP (primal and dual).
  void unscale(const OcpQpSolution& scaled, OcpQpSolution& original) const;

 private:
  OcpQp scaled_;
  double c_ = 1.0;
  std::vector<Eigen::VectorXd> du_, dx_, eg_, rho_;   // cumulative factors; rho_: per soft row
  std::vector<Eigen::VectorXd> inc_u_, inc_x_, inc_g_;  // per-iteration increments
};

}  // namespace hc::ocp
