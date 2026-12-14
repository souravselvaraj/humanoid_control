// Publication gate for centroidal MPC plans, in physical units (D-020 with amendment 1; review finding 2,
// D-041). One gate for every user: the MPC runner and the solver benchmarks. It is evaluated on every solved
// plan, independently of the solver's status (which it never trusts), and checks:
//   - finiteness of every state and input of the horizon;
//   - initial-state consistency: x_0 (-) x_init (the measured state the plan claims to start from);
//   - the nonlinear dynamics defects F(x_k, u_k) (-) x_k+1 of EVERY stage (RTI leaves second-order defects):
//     physical thresholds on the stages the WBC can sample, tail_factor times them beyond;
//   - the original physical constraints (wrench cones, friction, swing wrenches, stance rows, joint position and
//     velocity limits, lift-off ceilings) on every stage the WBC can sample within the policy's validity.
// A plan is published only if all hold; otherwise the previous policy stays in force until its validity
// expires (the controller decides what happens then).
#pragma once

#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"

#include <Eigen/Core>

#include <pinocchio/multibody/data.hpp>

#include <array>
#include <memory>
#include <vector>

namespace hc::common {
class WorkerPool;
}  // namespace hc::common

namespace hc::mpc {

struct GateSettings {
  // Stages 0 .. stages-1 are judged for the physical constraints: those the WBC can sample within the policy's
  // validity (CentroidalMpc sets stages = floor(policy_validity / dt) + 1; before D-041 a fixed 3 judged only
  // 0.06 s of a 0.1 s policy). Finiteness and defects are judged on the whole horizon.
  int stages = 6;
  double cone_violation = 1.0;       // max(cone rows * wrench) [N, N m]
  double friction_use = 1.0;         // |f_t| / (mu f_n)
  double swing_wrench = 1.0;         // |w| of a swing foot [N, N m]
  double stance_residual_lin = 0.01; // stage-0 stabilized stance row |J v + kc e| [m/s]
  double stance_residual_ang = 0.05; // [rad/s]
  double joint_limit = 1e-3;         // position-limit violation [rad]
  double joint_velocity = 1e-3;      // velocity-limit violation [rad/s]
  double fz_ceiling = 1.0;           // normal force above the stage's lift-off ceiling [N] (D-033)
  // Initial state |x_0 (-) x_init| per group (the SQP's initial-state constraint holds after a full step).
  double initial_state = 1e-6;       // [m/s, m, rad] (any group)
  // Nonlinear dynamics defect |F(x_k, u_k) (-) x_k+1| per group on the judged (sampled) stages. Physical
  // thresholds (D-041, MATHEMATICS §14), at dt = 0.02 s: each one is a rate-equivalent error at most comparable to
  // the estimator's (velocity 25 mm/s, angular rate 50 mrad/s) or the sole (CoP-equivalent 5 mm), and over the 5
  // executed transitions it accumulates to at most the MPC's own cost tolerance sigma.
  double defect_hlin = 0.01;         // [m/s]: CoM velocity; 5 x = sigma_hlin
  double defect_hang = 1.0e-3;       // [m^2/s]: L/m; CoP-equivalent delta / (g dt) = 5.1 mm; 5 x = sigma_hang
  double defect_pos = 5e-4;          // [m]: base velocity-equivalent 25 mm/s
  double defect_ori = 1e-3;          // [rad]: base angular-rate-equivalent 50 mrad/s
  double defect_joint = 1e-3;        // [rad]: joint-velocity-equivalent 50 mrad/s
  // Stages beyond the judged ones are re-solved many times before they are executed (one RTI iteration per tick);
  // their defects are bounded by this factor times the thresholds above: a defect at that bound is brought within
  // the window threshold by one more iteration (measured quadratic contraction, D-041). Larger: divergence.
  double tail_factor = 10.0;
  bool check_defects = true;         // false: skip the defect evaluation (overhead measurement only)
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
  bool finite = true;                  // every x_k, u_k of the horizon
  double initial_state_error = 0.0;    // max abs of x_0 (-) x_init
  // Max over the horizon of each defect group, and the stage of the largest (relative to its threshold).
  double defect_hlin = 0.0, defect_hang = 0.0, defect_pos = 0.0, defect_ori = 0.0, defect_joint = 0.0;
  int defect_stage = -1;               // stage of the largest defect relative to its threshold
  std::array<int, 5> defect_group_stage{{-1, -1, -1, -1, -1}};  // per group (hlin, hang, pos, ori, joint): stage of its max
  // Per-stage defects of the three nonlinear groups (diagnostics; hbar_lin and joints are linear in the dynamics).
  static constexpr int kMaxStages = 64;
  std::array<float, kMaxStages> stage_hang{}, stage_pos{}, stage_ori{};
  double stance_res_max = 0.0;         // stance rows (stabilized) over the judged stages k >= 1: linear [m/s]
  double stance_res_max_ang = 0.0;     // ... angular [rad/s]
  bool defect_in_tail = false;         // the worst defect (relative) lies beyond the judged stages
  int stages_judged = 0;
  double gate_us = 0.0;                // time of the whole gate
};

// Preallocated evaluation buffers for the gate (one per MPC; no allocation per call once sized).
struct GateWorkspace {
  std::vector<ocp::StageEvaluation> e;
  Eigen::VectorXd d;
  std::vector<Eigen::VectorXd> dk;          // per-stage defect F(x_k, u_k) (-) x_k+1 (D-053: stages may run in parallel)
  std::unique_ptr<pinocchio::Data> data;   // stage-0 sole state at the measured state (no Data construction per call)
  CentroidalOcp::SoleStateWork sole;       // ... and its buffers
  void allocate(const CentroidalOcp& ocp);
};

// Wrench metrics of stage k's input u (cone rows in the stage's foothold axes): updates g.
void wrenchMetrics(const CentroidalOcp& ocp, int k, const Eigen::VectorXd& u, PlanGate& g);
// The gate on a plan (xs, us) computed from x_init (MPC thread). pool (optional, D-053): the per-stage nonlinear
// evaluations run on it; the criteria are then reduced in stage order, so the verdict is identical to the serial gate.
PlanGate judgePlan(const CentroidalOcp& ocp, const Eigen::VectorXd& x_init, const std::vector<Eigen::VectorXd>& xs,
                   const std::vector<Eigen::VectorXd>& us, const GateSettings& s, GateWorkspace& ws,
                   common::WorkerPool* pool = nullptr);
// Convenience: allocates its workspace (benchmarks, tests).
PlanGate judgePlan(const CentroidalOcp& ocp, const Eigen::VectorXd& x_init, const std::vector<Eigen::VectorXd>& xs,
                   const std::vector<Eigen::VectorXd>& us, const GateSettings& s = {});

}  // namespace hc::mpc
