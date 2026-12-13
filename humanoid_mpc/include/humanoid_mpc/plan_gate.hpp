// Publication gate for centroidal MPC plans, in physical units (D-020 with amendment 1). One gate for every
// user: the MPC runner and the solver benchmarks. A plan is published only if its first stages satisfy
// the contact, friction and limit rows to the tolerances below; otherwise the previous policy stays in
// force until its validity expires (the controller decides what happens then).
#pragma once

#include "humanoid_interface/centroidal_ocp.hpp"

#include <Eigen/Core>

#include <vector>

namespace hc::mpc {

struct GateSettings {
  int stages = 3;                    // stages 0 .. stages-1 are judged (the ones the WBC can sample)
  double cone_violation = 1.0;       // max(cone rows * wrench) [N, N m]
  double friction_use = 1.0;         // |f_t| / (mu f_n)
  double swing_wrench = 1.0;         // |w| of a swing foot [N, N m]
  double stance_residual_lin = 0.01; // stage-0 stabilized stance row |J v + kc e| [m/s]
  double stance_residual_ang = 0.05; // [rad/s]
  double joint_limit = 1e-3;         // position-limit violation [rad]
  double joint_velocity = 1e-3;      // velocity-limit violation [rad/s]
  double fz_ceiling = 1.0;           // normal force above the stage's lift-off ceiling [N] (D-033)
};

struct PlanGate {
  bool pass = true;
  const char* reason = "";           // first failed criterion (static string; no allocation)
  double cop_margin_mm = 1e9, friction_use = 0.0, cone_violation = 0.0, swing_wrench = 0.0;
  // Stage-0 stance contact: the stabilized rows J v + kc e (sole frame) are gated; the commanded sole
  // velocity J v (= -kc e on a consistent plan) is a metric only (D-020 amendment).
  double stance_res_lin = 0.0, stance_res_ang = 0.0, sole_vel_lin = 0.0, sole_vel_ang = 0.0;
  double joint_limit_violation = 0.0, joint_vel_violation = 0.0;
  double fz_ceiling_violation = 0.0;  // max(f_z - ceiling) over the judged stance stages [N]
  int unloaded_stance = 0;
};

// Wrench metrics of stage k's input u (cone rows in the stage's foothold axes): updates g.
void wrenchMetrics(const CentroidalOcp& ocp, int k, const Eigen::VectorXd& u, PlanGate& g);
// The gate on a plan (xs, us) computed from x_init. Allocates (diagnostic evaluation): MPC thread only.
PlanGate judgePlan(const CentroidalOcp& ocp, const Eigen::VectorXd& x_init, const std::vector<Eigen::VectorXd>& xs,
                   const std::vector<Eigen::VectorXd>& us, const GateSettings& s = {});

}  // namespace hc::mpc
