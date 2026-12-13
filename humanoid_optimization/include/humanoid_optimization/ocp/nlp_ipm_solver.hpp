// EXPERIMENTAL (option O2): NLP-level primal-dual interior point for multiple-shooting OCPs
// (docs/MATHEMATICS.md §8). Not a general-purpose NLP solver: Gauss-Newton Hessian, the problem's
// box/general rows as inequalities h(x,u) >= 0 with slacks and duals, equalities eliminated by the
// O1 projection, one Riccati factorization per iteration (HPIPM with no inequality rows).
//
// Design follows OCS2's IpmSolver (BSD-3; studied, re-derived, not copied). Acceptance is identical to
// SqpSolver: NLP KKT residuals from the same KktChecker on the same linearization, with feasibility
// and complementarity evaluated from the constraint VALUES h(x,u), never from the slacks.
// Soft rows are not supported (Unsupported). No heap allocation inside solve() after construction.
#pragma once

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"
#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "humanoid_optimization/qp/projected_hpipm_solver.hpp"

#include <vector>

namespace hc::ocp {

enum class IpmStatus {
  Converged,          // NLP residuals below the SQP tolerances
  IterationLimit,     // see residuals (the normal RTI outcome)
  StepFailure,        // Newton step (condensed QP) not solved or failed its independent KKT check
  LineSearchFailure,
  EvaluationFailure,
  InvalidInput,
  Unsupported,        // soft rows
};
const char* toString(IpmStatus status);

struct IpmSettings {
  int max_iterations = 50;
  // Barrier: mu <- max(mu_target, min(mu_linear * mu, mu^mu_superlinear)) when E_mu <= barrier_tol_factor * mu.
  double mu_initial = 1e-2;
  double mu_target = 1e-9;
  double mu_linear = 0.2;
  double mu_superlinear = 1.5;
  double barrier_tol_factor = 10.0;
  double fraction_to_boundary = 0.995;
  double slack_floor = 1e-4, dual_floor = 1e-4, init_margin = 0.01;  // IPOPT/OCS2 initialization
  // Warm start across solves: keep slacks, duals and mu (shiftDuals() moves them with the trajectory).
  // reset_barrier: start every solve from mu_initial (slacks/duals still warm).
  bool reset_barrier = false;
  // Convergence (identical meaning and defaults to SqpSettings).
  double tol_stationarity = 1e-6, tol_primal = 1e-8, tol_dual = 1e-8, tol_complementarity = 1e-6;
  double regularization = 1e-9;
  bool line_search = true;
  double armijo = 1e-4, backtrack = 0.5;
  int max_backtracks = 10;
  double penalty_min = 1.0, penalty_factor = 1.1;
  // Independent check of each Newton step (the condensed LQ problem, no inequality rows): primal parts
  // absolute; stationarity relative to the magnitude of its terms (stationarity_scale), since lambda/s
  // makes the condensed Hessian entries grow as mu -> 0. This is an inexact-Newton accuracy check of
  // the linear solve, NOT the convergence test (which uses the absolute NLP tolerances above).
  double step_primal_tol = 1e-8;
  double step_stationarity_rtol = 1e-9;
  // Adaptive real-time budget (same semantics as SqpSettings): see StopReason.
  int min_iterations = 1;
  double time_budget_us = 0.0;  // 0: off
  double rti_primal_threshold = -1.0, rti_stationarity_threshold = -1.0;  // < 0: off
  qp::HpipmSettings qp;
};

struct IpmTimings {
  double evaluate_values = 0.0, evaluate_derivatives = 0.0, linearize = 0.0, condense = 0.0;
  double qp_project = 0.0, qp_pack = 0.0, qp_solve = 0.0, qp_recover = 0.0, qp_check = 0.0;
  double step = 0.0, line_search = 0.0, residuals = 0.0;
  int evaluations_values = 0, evaluations_derivatives = 0;
};

struct IpmResult {
  IpmStatus status = IpmStatus::InvalidInput;
  StopReason stop = StopReason::Failure;
  int iterations = 0;
  NlpResiduals residuals;     // at the returned iterate (same definition as SqpResult::residuals)
  double mu = 0.0;            // barrier parameter at return
  double max_violation = 0.0; // max(0, -h) over active inequality sides, from h(x,u) (not from slacks)
  double max_slack_gap = 0.0; // max |h - s|
  double min_slack = 0.0;
  int qp_iterations = 0;      // HPIPM iterations (0 per Newton step when only equalities remain)
  double min_alpha = 1.0;     // smallest accepted primal step in this solve
  double min_alpha_boundary = 1.0;  // smallest fraction-to-boundary bound alpha_s in this solve
  IpmTimings timings;
  double time_total_us = 0.0;
};

class NlpIpmSolver {
 public:
  explicit NlpIpmSolver(const NonlinearOcp& problem, int max_iterations_cap = 200,
                        ProjectionSettings projection = {});

  // xs, us: initial guess in, iterate out (last accepted iterate on failure). Slacks, duals and mu are
  // kept between calls (warm start) unless resetDuals() was called.
  IpmResult solve(const VectorXd& x_init, std::vector<VectorXd>& xs, std::vector<VectorXd>& us,
                  const IpmSettings& settings);
  void shiftDuals();  // receding horizon: shift slacks/duals by one stage (repeat the last stage)
  void resetDuals();  // next solve initializes slacks/duals from h and starts from mu_initial

 private:
  bool evaluateAll(const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us, bool derivatives,
                   std::vector<StageEvaluation>& evals);
  void linearize(const VectorXd& x_init, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us,
                 double regularization);
  // Constraint values h of every side at evals (inactive and equality sides: flagged inactive).
  void computeSides(const std::vector<VectorXd>& us, const std::vector<StageEvaluation>& evals,
                    std::vector<VectorXd>& h, bool update_active);
  void condense(double mu);
  double merit(const VectorXd& x_init, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us,
               const std::vector<StageEvaluation>& evals, const std::vector<VectorXd>& h,
               const std::vector<VectorXd>& s, double mu, double penalty, double* violation, double* noise);
  NlpResiduals residuals();

  const NonlinearOcp& problem_;
  int N_;
  int max_iterations_cap_;
  std::vector<StageDims> dims_;
  OcpQp qp_, cqp_;
  OcpQpSolution csol_, res_sol_;
  qp::ProjectedHpipmSolver backend_;
  KktChecker checker_, step_checker_;
  std::vector<StageEvaluation> evals_, evals_trial_;
  std::vector<VectorXd> xs_trial_, us_trial_, defect_, tangent_;
  std::vector<MatrixXd> jac_;
  // Per stage, per side (index 2 * row + {0 lower, 1 upper}; rows ordered [box-u | box-x | general]).
  std::vector<VectorXd> s_, lam_, h_, h_trial_, ds_, dl_, s_trial_, active_, initialized_;
  std::vector<VectorXd> dv_, w_, c_;   // row value step, condensing weights/coefficients (general rows)
  std::vector<MatrixXd> wd_;           // scratch: diag(w) D, diag(w) C
  std::vector<MatrixXd> wc_;
  double mu_ = 0.0;
  bool fresh_ = true;  // no warm duals available
};

}  // namespace hc::ocp
