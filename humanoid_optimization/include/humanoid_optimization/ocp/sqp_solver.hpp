// Minimal multiple-shooting SQP on manifolds with an HPIPM QP backend (docs/MATHEMATICS.md §4).
//
// - Gauss-Newton Hessian + Levenberg-Marquardt regularization; all constraints explicit in the QP.
// - Step acceptance: l1 exact-penalty merit, Armijo backtracking (bounded); no step is forced.
// - QP convergence (HPIPM status + independent KKT check) and NLP convergence (KKT residuals of the
//   problem at the iterate, with the latest multipliers) are evaluated and reported separately.
// - Full SQP (iterate to tolerance) and iteration-limited RTI use the same code path.
// - No heap allocation inside solve() after construction (if the problem's evaluate() does not allocate).
#pragma once

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"
#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "humanoid_optimization/ocp/qp_scaling.hpp"
#include "humanoid_optimization/qp/projected_hpipm_solver.hpp"

#include <functional>
#include <memory>
#include <vector>

namespace hc::common {
class WorkerPool;
}  // namespace hc::common

namespace hc::ocp {

enum class SqpStatus {
  Converged,          // all NLP residuals below tolerance
  IterationLimit,     // max_iterations reached (the normal outcome of RTI); see residuals
  QpFailure,          // QP not solved or failed the independent KKT check: iterate unchanged
  LineSearchFailure,  // no step satisfied the Armijo condition: iterate unchanged
  EvaluationFailure,  // non-finite values from the problem
  InvalidInput,       // wrong trajectory sizes or non-finite initial data
};
const char* toString(SqpStatus status);

// How each SQP subproblem is handed to HPIPM (docs/MATHEMATICS.md §6, D-017).
//   Full:               all rows, equalities as lb == ub pairs (reference path).
//   ProjectEqualities:  inactive rows removed, input equalities eliminated (O1); the solution is mapped
//                       back to the full QP and checked there, so acceptance is identical.
enum class QpStrategy { Full, ProjectEqualities };

// QP backend configuration (fixed at construction). Implicitly constructible from a QpStrategy.
struct QpBackendOptions {
  QpBackendOptions(QpStrategy s = QpStrategy::Full) : strategy(s) {}  // NOLINT(google-explicit-constructor)
  QpStrategy strategy;
  bool scaling = false;  // structure-preserving Ruiz scaling before the QP solve (MATHEMATICS.md §7)
  ProjectionSettings projection;
  ScalingSettings scaling_settings;
};

// Why an iteration-limited solve returned (real-time iteration budget, MATHEMATICS.md §4).
enum class StopReason {
  Converged,     // NLP tolerances met
  Residual,      // rti thresholds met after >= min_iterations: good enough for this tick
  TimeBudget,    // the next iteration was predicted to overrun time_budget_us
  IterationCap,  // max_iterations reached
  Failure,       // QP / line search / evaluation failure (see status)
};
const char* toString(StopReason reason);

struct SqpSettings {
  int max_iterations = 50;  // RTI: 1 (or a small number); hard cap of the adaptive budget
  // Adaptive real-time iteration: after min_iterations, stop when the NLP residuals are below the rti
  // thresholds (nominal operation: typically after 1 iteration) and continue otherwise (after a
  // disturbance or mode change), but never start an iteration predicted (longest iteration so far in
  // this solve) to overrun time_budget_us.
  int min_iterations = 1;
  double time_budget_us = 0.0;  // 0: off
  double rti_primal_threshold = -1.0, rti_stationarity_threshold = -1.0;  // < 0: off
  double tol_stationarity = 1e-6;
  double tol_primal = 1e-8;  // defects, initial state, equality and inequality violation
  double tol_dual = 1e-8;
  double tol_complementarity = 1e-6;
  double regularization = 1e-9;  // Levenberg-Marquardt term added to Q and R
  bool line_search = true;
  double armijo = 1e-4;
  double backtrack = 0.5;
  int max_backtracks = 10;
  double penalty_min = 1.0;     // lower bound and initial value of the l1 merit penalty (reset every solve)
  double penalty_factor = 1.1;  // kappa in Powell's update mu_k = max(kappa |lambda|, (mu_{k-1} + kappa |lambda|) / 2)
  KktTolerances qp_acceptance{1e-6, 1e-7, 1e-8, 1e-6};  // independent check of each QP solution
  qp::HpipmSettings qp;
  // Central-path warm start of the QPs (D-059; overrides qp.warm_start): the previous QP's multipliers and soft slacks
  // (shifted by shiftQpGuess() between requests), a zero primal step, projected onto the central path at mu. A solve that
  // HPIPM or the independent KKT check does not accept is repeated cold in the same iteration (SqpIterationInfo::cold_retry).
  bool qp_warm_start = false;
  double warm_mu_shifted = 1e-1;  // the first QP after a shift (another measured state, another horizon)
  double warm_mu_next = 1e-3;     // a QP at the next iterate of the same request
  // Evaluate derivatives, linearize and compute the NLP residuals at the iterate returned after the LAST iteration (D-053).
  // Needed for the convergence test of the last iteration, the residual-based RTI stop, residuals and lastQp() at the
  // returned iterate. A fixed-iteration RTI whose caller certifies the plan independently (the MPC's gate) does not
  // need it: without it, solve() returns with status IterationLimit, residuals_valid = false, and lastQp() holding the
  // linearization the last QP was built from. Calling solve() again on the returned trajectory then evaluates exactly
  // the linearization that was skipped, so a later continuation (adaptive RTI) computes nothing twice.
  bool final_linearization = true;
};

// KKT residuals of the nonlinear problem at an iterate (QP KKT of its linearization at step 0).
struct NlpResiduals {
  double stationarity = 0.0;
  double defect = 0.0;           // max |F(x_k, u_k) (-) x_{k+1}|
  double initial_state = 0.0;    // max |x_init (-) x_0|
  double equality = 0.0;         // hard equality rows
  double primal = 0.0;           // hard inequality violation
  double dual = 0.0;
  double complementarity = 0.0;
  double max_soft_slack = 0.0;   // largest relaxation of a soft row (reported, never hidden)
  double cost = 0.0;             // stage costs + soft penalties
  bool finite = true;
  double maxPrimal() const;
};

struct SqpIterationInfo {
  qp::QpSolveInfo qp;
  KktResiduals qp_kkt;   // independent check of the QP solution
  double alpha = 0.0;
  int backtracks = 0;
  double merit = 0.0;    // merit after the step
  double merit_before = 0.0;
  double directional_derivative = 0.0;  // D used in the Armijo test (must be < 0 for descent)
  double penalty = 0.0;
  NlpResiduals nlp;      // at the new iterate
  bool warm = false;        // the QP was started from the previous multipliers (D-059)
  bool cold_retry = false;  // ... was not accepted and was solved again cold
  double time_us = 0.0;  // wall time of the iteration: QP, step, evaluation and linearization at the new iterate, residuals
};

// Wall-clock breakdown of one solve() in microseconds, accumulated over its iterations.
struct SqpTimings {
  double evaluate_values = 0.0;       // problem evaluate() without derivatives (line-search trials)
  double evaluate_derivatives = 0.0;  // problem evaluate() with derivatives (values + Jacobians)
  double linearize = 0.0;             // QP construction: defects, A = J Fx, B = J Fu, delta bounds
  double qp_pack = 0.0;               // wrapper: validation and copying into HPIPM
  double qp_solve = 0.0;              // d_ocp_qp_ipm_solve only
  double qp_unpack = 0.0;             // copying the solution out of HPIPM
  double qp_project = 0.0;            // O1: equality elimination and reduced-QP construction (+ warm start map)
  double qp_recreate = 0.0;           // O1: in-place HPIPM re-creation when the reduced dimensions change
  double qp_recover = 0.0;            // O1: mapping the reduced solution back (primal and dual)
  double qp_scale = 0.0;              // scaling: computing factors, scaling data, unscaling the solution
  double qp_check = 0.0;              // independent KKT check of each QP solution
  double line_search = 0.0;           // retractions, merit evaluations (excluding evaluate_values)
  double residuals = 0.0;             // NLP KKT residuals at the new iterate
  double logging = 0.0;               // iteration log
  int evaluations_values = 0;         // number of evaluateAll(values) calls (line-search trials)
  int evaluations_derivatives = 0;
};

struct SqpResult {
  SqpStatus status = SqpStatus::InvalidInput;
  StopReason stop = StopReason::Failure;
  int iterations = 0;
  NlpResiduals residuals;  // at the returned iterate (valid when residuals_valid)
  bool residuals_valid = false;  // false: no linearization at the returned iterate (final_linearization off, or failure)
  int qp_iterations = 0;   // total interior-point iterations (cold re-solves included)
  int cold_retries = 0;    // warm-started QPs repeated cold (D-059)
  SqpTimings timings;
  double time_total_us = 0.0;
};

class SqpSolver {
 public:
  explicit SqpSolver(const NonlinearOcp& problem, qp::HpipmMode mode = qp::HpipmMode::Balance,
                     int max_iterations_cap = 200, int qp_iteration_cap = 100,
                     QpBackendOptions qp_options = {});

  // xs[k] (storage, k = 0..N) and us[k] (k = 0..N-1): initial guess in, iterate out. On QpFailure,
  // LineSearchFailure or EvaluationFailure the trajectory is the last accepted iterate.
  SqpResult solve(const VectorXd& x_init, std::vector<VectorXd>& xs, std::vector<VectorXd>& us, const SqpSettings& settings);

  // Receding horizon (D-059): the stored QP multipliers move n stages forward in time with the trajectory guess (stage k
  // takes stage k + n; the last ones are repeated). dropQpGuess(): the next QP is solved cold. Allocation-free.
  void shiftQpGuess(int n);
  void dropQpGuess() { have_guess_ = false; }
  const std::vector<SqpIterationInfo>& iterationLog() const { return log_; }
  // Stage-local work on a persistent worker pool (D-053; non-owning; nullptr: serial). Evaluation and linearization use
  // it only if problem.parallelStages(); the QP backend (projection, recovery) and the KKT checker always may. Each is a
  // separate fork-join region, so no stage's scratch is used by two regions at once (linearize(k) uses the problem's
  // stage k+1 scratch through differenceJacobian). Results are identical to the serial loops.
  void setWorkerPool(common::WorkerPool* pool);
  // Diagnostics (D-059): called after every QP solve with the problem, the solution, HPIPM's report and the iteration.
  std::function<void(const OcpQp&, const OcpQpSolution&, const qp::QpSolveInfo&, int)> on_qp;
  const OcpQpSolution& lastQpSolution() const { return qp_sol_; }  // multipliers of the last QP
  const OcpQp& lastQp() const { return qp_; }                      // linearization at the returned iterate

 private:
  bool evaluateAll(const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us, bool derivatives,
                   std::vector<StageEvaluation>& evals);
  void linearize(const VectorXd& x_init, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us,
                 double regularization);
  // Merit components at (xs, us) given evaluations (no derivatives needed).
  double merit(const VectorXd& x_init, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us,
               const std::vector<StageEvaluation>& evals, double penalty, double* hard_violation, double* soft_cost,
               double* noise);
  NlpResiduals nlpResiduals(double equality_tol);
  double multiplierNorm() const;

  const NonlinearOcp& problem_;
  int N_;
  int max_iterations_cap_;
  std::vector<StageDims> dims_;
  OcpQp qp_;
  OcpQpSolution qp_sol_, zero_step_;
  bool have_guess_ = false, guess_shifted_ = false;  // qp_sol_ holds the multipliers of an accepted QP (D-059)
  std::unique_ptr<qp::OcpQpBackend> qp_solver_;
  KktChecker checker_;
  std::vector<StageEvaluation> evals_, evals_trial_;
  std::vector<VectorXd> xs_trial_, us_trial_, defect_, tangent_;
  std::vector<MatrixXd> jac_;
  std::vector<SqpIterationInfo> log_;
  std::vector<char> stage_ok_;              // per-stage finiteness of an evaluation pass
  common::WorkerPool* pool_ = nullptr;      // problem-stage regions (null unless the problem allows it)
};

// Receding-horizon warm start: shift the trajectory one stage forward in time, repeating the last
// state and input. Allocation-free.
void shiftTrajectory(std::vector<VectorXd>& xs, std::vector<VectorXd>& us);

}  // namespace hc::ocp
