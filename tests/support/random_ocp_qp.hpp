// Test/benchmark support: random structured OCP-QPs that are feasible by construction.
//
// A nominal trajectory (x_bar, u_bar) is simulated from x0 through the random dynamics; every bound
// and every equality is placed around it, so the nominal trajectory is feasible. Random gradients
// (q, r) pull the optimum away from it so that inequalities become active. All data vary per stage
// and are asymmetric (nonzero S, q, r, b; general rows use both C and D) to expose ordering and
// transposition errors. Options mimic the M7 humanoid QP: boxes, one-sided cone-like rows on the
// first n_wrench inputs, stance equality rows, and a time-varying contact schedule via masks.
#pragma once

#include "humanoid_optimization/ocp/ocp_qp.hpp"

namespace hc::test {

struct RandomQpOptions {
  int nx = 4, nu = 2, N = 10;
  unsigned seed = 1;
  int nbx = 0;                   // boxes on the first nbx state components (stages >= 1)
  int n_general = 0;             // two-sided general rows (C and D)
  int n_wrench = 0;              // the first n_wrench inputs behave like contact wrenches
  int n_cone = 0;                // one-sided cone-like rows on the wrench inputs (D only)
  int n_equality = 0;            // stance equality rows (C and D) per stage
  bool near_rank_deficient = false;  // add an equality row = previous row + 1e-8 * noise
  bool contact_schedule = false;     // alternate stance/swing segments of `segment` stages
  int segment = 5;
  int schedule_phase = 0;            // shifts the stance/swing pattern (mode switches between solves)
  double margin = 0.3;               // half-width scale of the bounds around the nominal trajectory
  double cost_condition_exp = 0.0;   // cost weights scaled by 10^U(-e, e)
  double state_scale_exp = 0.0;      // states scaled by T = diag(10^U(-e, e))
  bool infeasible = false;           // unreachable terminal box on x_N[0]
  // Nonlinear dynamics x+ = A x + B u + b + gamma tanh(M x) (gamma = 0: linear). The nominal trajectory
  // (around which all bounds and equalities are placed) is simulated with these dynamics, so the
  // nonlinear problem is feasible by construction.
  double gamma = 0.0;
  // Humanoid-representative structure (M1 option comparison): equality rows depend only on the
  // non-wrench inputs (stance no-slip constrains joint velocities, not contact wrenches), so the
  // projection support excludes the wrench inputs and the cone rows keep D_J = 0.
  bool structured_equalities = false;
  // Physical magnitude of the wrench inputs (e.g. 100 N): u_wrench = wrench_scale * u_normalized,
  // applied as an exact change of variables after generation (bounds, B, D, R, S, r, nominal).
  double wrench_scale = 1.0;
};

struct RandomOcp {
  ocp::OcpQp qp;                    // linear-quadratic data (A, B, b are the linear part)
  std::vector<Eigen::MatrixXd> M;   // nonlinearity matrices per stage (k < N)
  std::vector<Eigen::VectorXd> x_nominal, u_nominal;  // the feasible trajectory the constraints are built around
};
RandomOcp makeRandomOcp(const RandomQpOptions& opt);

// Stage k is "stance" when the schedule is off or ((k + phase) / segment) is even.
bool isStance(const RandomQpOptions& opt, int k);
// Problems built with options that differ only in seed/schedule_phase/margin/infeasible have identical
// dimensions, so their data can be copied into the same OcpQp/solver (mode switch, no reallocation).
ocp::OcpQp makeRandomOcpQp(const RandomQpOptions& opt);

// Copy of `hard` with ns soft rows at every stage 1..N-1: the first state box (tightened to width 1e-3
// around its midpoint so that it is violated), input box 13 and the first general row; penalties
// Z = 1e-2, z = 10 (exact-L1 dominated). Requires nbx >= 1, nu >= 14, ng >= 1 at those stages.
ocp::OcpQp withSoftRows(const ocp::OcpQp& hard);

}  // namespace hc::test
