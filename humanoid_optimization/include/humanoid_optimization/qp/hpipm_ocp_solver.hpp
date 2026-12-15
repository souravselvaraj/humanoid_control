// HPIPM (interior point, Riccati-based, BLASFEO) backend for ocp::OcpQp.
//
// - All HPIPM memory is allocated in the constructor; solve() does not allocate.
// - Two entry points: an OcpQp with exactly the construction dimensions, or per-stage views whose
//   dimensions may change between solves (reduced QPs, contact modes). On a dimension change the HPIPM
//   structures are re-created in place in the construction-time memory (DimensionMismatch if the new
//   dimensions need more memory than the construction dimensions).
// - x0 is eliminated (HPIPM nx[0] = 0), see docs/MATHEMATICS.md §3.
// - Inputs are validated before HPIPM is called (sizes, finiteness, masks, bound ordering).
// - The returned status reports what HPIPM did. Whether a solution is acceptable is decided by the
//   caller with the independent ocp::KktChecker; a returned vector is never valid by itself.
#pragma once

#include "humanoid_optimization/ocp/ocp_qp.hpp"

#include <memory>
#include <vector>

namespace hc::common {
class WorkerPool;
}  // namespace hc::common

namespace hc::qp {

enum class HpipmMode { SpeedAbs, Speed, Balance, Robust };

// None: cold start. Primal: HPIPM warm_start = 1 (uses u, x). PrimalDual: warm_start = 2 (uses u, x,
// pi, lambda and the constraint slacks t, which this wrapper recomputes from the primal guess).
// PrimalDual is NOT used by the SQP: measured harmful in receding-horizon sequences with equality rows
// (0.2 % accepted; docs/DECISIONS.md D-015). Kept for experiments only.
// CentralPath (D-059): a primal-dual guess with every (slack s, multiplier l) pair projected onto the central path at
// warm_mu: t = (s - l + sqrt((s - l)^2 + 4 mu)) / 2, lambda = t - s + l (so t lambda = mu and t - lambda = s - l), started
// with HPIPM's hot start (warm_start = 3), which keeps the iterate instead of clipping it to 0.1. A pair with s >> l stays
// inactive (t ~ s, lambda ~ mu / s), one with l >> s stays active; mu sets how far from the boundary the iteration starts.
enum class WarmStart { None, Primal, PrimalDual, CentralPath };

// Per-solve options. The mode and the iteration cap are construction-time parameters because they
// change HPIPM's workspace layout (Riccati variant, LQ factorization, statistics storage).
struct HpipmSettings {
  int iter_max = 50;  // must be <= the solver's iteration cap
  double tol_stat = 1e-8;
  double tol_eq = 1e-8;
  double tol_ineq = 1e-8;
  double tol_comp = 1e-8;
  WarmStart warm_start = WarmStart::None;
  double warm_mu = 1e-2;   // CentralPath: the barrier value of the start (objective units)
  double mu0 = 0.0;        // <= 0: HPIPM mode default
  double reg_prim = -1.0;  // < 0: HPIPM mode default
};

enum class QpStatus {
  Success,               // HPIPM converged to its tolerances (still check with KktChecker)
  MaxIterations,         // iteration limit reached: not converged
  MinStep,               // step length below minimum: not converged (typical for infeasible problems)
  NaNSolution,           // NaN detected inside HPIPM
  InconsistentEquality,  // HPIPM INCONS_EQ
  InvalidInput,          // non-finite data, mask not in {0,1}, or active lb > ub; HPIPM not called
  DimensionMismatch,     // problem data does not match the solver dimensions; HPIPM not called
};

const char* toString(QpStatus status);

struct QpSolveInfo {
  QpStatus status = QpStatus::InvalidInput;
  int iterations = 0;
  // Residuals as reported by HPIPM (for diagnostics only; acceptance uses KktChecker).
  double res_stat = 0.0, res_eq = 0.0, res_ineq = 0.0, res_comp = 0.0;
  double pack_us = 0.0, solve_us = 0.0, unpack_us = 0.0;
  bool recreated = false;   // HPIPM structures re-created for new dimensions (cost in recreate_us)
  double recreate_us = 0.0;
  // Set by solvers that eliminate equalities (EqualityProjection): time spent before/after HPIPM.
  double project_us = 0.0, recover_us = 0.0;
  // Set by ScaledBackend: computing the scaling and mapping data and solution (both directions).
  double scale_us = 0.0;
};

// Common interface of the two QP strategies used by the SQP: HpipmOcpSolver (all rows given to HPIPM)
// and ProjectedHpipmSolver (equalities eliminated first, docs/MATHEMATICS.md §6). Both return the
// solution of the full QP in its own coordinates, so the caller's independent KKT check is the same.
class OcpQpBackend {
 public:
  virtual ~OcpQpBackend() = default;
  virtual QpSolveInfo solve(const ocp::OcpQp& qp, ocp::OcpQpSolution& sol, const HpipmSettings& settings) = 0;
  // Stage-local work (projection, recovery) on a worker pool (D-053); non-owning, nullptr: serial. Default: unused.
  virtual void setWorkerPool(common::WorkerPool*) {}
};

class HpipmOcpSolver : public OcpQpBackend {
 public:
  explicit HpipmOcpSolver(const std::vector<ocp::StageDims>& dims, HpipmMode mode = HpipmMode::Balance,
                          int iteration_cap = 100);
  ~HpipmOcpSolver() override;
  HpipmOcpSolver(const HpipmOcpSolver&) = delete;
  HpipmOcpSolver& operator=(const HpipmOcpSolver&) = delete;

  // Solves qp. `sol` is read as the warm start when settings.warm_start != None. Unless the status
  // is InvalidInput or DimensionMismatch (HPIPM not called), `sol` is overwritten with HPIPM's final
  // iterate, also when HPIPM did not converge: callers must check the status and the residuals.
  QpSolveInfo solve(const ocp::OcpQp& qp, ocp::OcpQpSolution& sol, const HpipmSettings& settings) override;

  // Same for a QP given as views (one per stage, N + 1). Each stage must keep the state dimension of the
  // construction dimensions; the other dimensions may change between solves. `sol` provides the
  // output arrays (and the primal warm start), sized for the dimensions of `stages`.
  QpSolveInfo solve(const std::vector<ocp::StageView>& stages, const Eigen::VectorXd& x0,
                    const std::vector<ocp::SolutionView>& sol, const HpipmSettings& settings);

  // Riccati quantities of the last factorization (dimensions of the last solve), stage >= 1 (x0 is
  // eliminated). K is nu x nx,
  // P is nx x nx. Meaning: see docs/MATHEMATICS.md (feedback gains are not a constrained policy).
  void riccatiGain(int stage, Eigen::MatrixXd& K) const;
  void riccatiCostToGo(int stage, Eigen::MatrixXd& P) const;

  HpipmMode mode() const;
  int iterationCap() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hc::qp
