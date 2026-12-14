// Lexicographic (strict-priority) weighted least squares with hard equality and inequality constraints,
// MATHEMATICS §11. Robot-independent; the whole-body controller builds the matrices.
//
//   hard:    E z = e,   l <= C z <= u                         (every level)
//   level k: minimize ||B_k z - r_k||^2 over the optimal set of levels 1..k-1     (B_k = W_k^{1/2} A_k)
//
// Equalities are eliminated once (z = zbar + N y, rank-revealing QR); after each level the level's rows
// are preserved exactly by restricting N to null(B_k N). One level = the weighted WBC.
#pragma once

#include "humanoid_optimization/qp/dense_qp.hpp"

#include <Eigen/Core>
#include <Eigen/QR>

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace hc::wbc {

struct WeightedRows {  // one priority level: minimize ||B z - r||^2 (weights already applied)
  Eigen::MatrixXd B;
  Eigen::VectorXd r;
};

struct LexSettings {
  double rank_tol = 1e-9;         // relative to the largest |R_ii| of each rank-revealing QR
  double epsilon = 1e-10;         // eps ||Z^T y||^2 on the directions a level leaves free (Z = null of its rows)
  double consistency_tol = 1e-8;  // |E zbar - e|_inf / max(1, |e|_inf) above this: inconsistent equalities
  double inherited_tol = 1e-7;    // levels k > 1: bound violations of the previous solution up to this size
                                  // (the QP tolerance) are accepted so that y = 0 stays feasible
  // On a first-level QP failure, classify it with a phase-1 problem over the equality null space:
  //   min t  s.t.  l_i - t ||C_i N|| <= C_i (zbar + N y) <= u_i + t ||C_i N||,  t >= 0
  // t* is the smallest uniform violation (a distance in the scaled variables) any z satisfying the hard
  // equalities must incur: t* > classify_tol proves the hard set infeasible (physical); otherwise the
  // failure was numerical. Costs one extra QP on failure ticks only.
  bool classify_failures = true;
  double classify_tol = 1e-6;
  // Proximal-point refinement of each level (MATHEMATICS §11, "Regularization bias"). The regularized level
  // QP is biased when hard inequalities couple the level's task directions to the free directions Z: its
  // task residual is off by up to sqrt(eps) ||Z^T y*|| (y*: an exact optimum). Each refinement re-solves the
  // level with the regularization re-centred at the current point, eps ||Z^T (y - y_j)||^2 (same Hessian),
  // which is the proximal-point method on the level's value function over Z: it converges to an exact
  // optimum. Iteration stops when the regularization's share of the stationarity, eps ||Z^T (y_j+1 - y_j)||
  // (scaled variables), is <= refine_tol, i.e. y_j+1 satisfies the UNREGULARIZED level's KKT conditions to
  // that tolerance. A level whose inequalities do not couple to Z has Z^T y = 0 after the first solve and is
  // never re-solved. 0 iterations: off (the one-shot regularized level).
  int refine_max_iter = 0;
  double refine_tol = 1e-9;
};

enum class LexStatus {
  Ok,
  InconsistentEqualities,  // E z = e has no solution (e.g. contact acceleration vs dynamics): physical
  FirstLevelQpFailure,     // hard inequalities with the equalities infeasible, or solver failure
  LaterLevelQpFailure,     // a level k > 1 failed: y = 0 was feasible, so this is NUMERICAL; z is the
                           // solution up to level k - 1 (hard constraints and higher levels hold)
};
const char* toString(LexStatus s);

struct LevelInfo {
  int rows = 0, dof_before = 0, dof_after = 0;
  double residual = 0.0;  // ||B_k z - r_k|| at this level's solution
  // Regularization bias (LexSettings::refine_*): ||Z^T y|| after the first solve (> 0 only when inequalities
  // couple the level to its free directions), the regularization's share of the stationarity at the returned
  // y (eps ||Z^T (y - centre)||: 0 means the unregularized level is solved to the QP tolerance), the number of
  // refinement solves, and ||B_k (z_first - z)||: how far the refinement moved this level's weighted residual
  // (the measured bias of the one-shot solution when refined to convergence).
  double free_motion = 0.0, reg_stationarity = 0.0, refine_shift = 0.0;
  int refine_iterations = 0;
  bool refine_failed = false;  // a refinement QP failed: the last successful iterate is returned
  bool qp_ok = true;
  int qp_status = 0;      // backend status code (HPIPM: 0 success, 1 max iterations, 2 minimum step, 3 NaN)
  int qp_iterations = 0;
  double qp_us = 0.0;
};

struct LexInfo {
  LexStatus status = LexStatus::Ok;
  int failed_level = -1;
  int equality_rank = 0;
  double equality_residual = 0.0;  // |E z - e|_inf at the returned z
  double inequality_violation = 0.0;  // max(0, l - C z, C z - u) at the returned z
  // First-level failure classification (LexSettings::classify_failures): t* (< 0: not computed), the row
  // of C most violated at the phase-1 solution and its violation in the units of C.
  double hard_infeasibility = -1.0;
  bool hard_set_infeasible = false;
  int worst_row = -1;
  double worst_row_violation = 0.0;
  std::vector<LevelInfo> levels;
  double total_us = 0.0;
};

// Workspace of nullSpaceAndParticular (reused: no allocation while the dimensions stay the same).
struct NullSpaceWork {
  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr;
  Eigen::MatrixXd Mt, Q;
  Eigen::VectorXd hws, pb, w1;
};

class LexicographicSolver {
 public:
  // One backend shared by every level (re-created by the backend when consecutive levels differ in size).
  explicit LexicographicSolver(std::unique_ptr<qp::DenseQpBackend> backend, LexSettings s = {});
  // One backend per level, created on first use: no re-creation when the levels differ (real-time use).
  LexicographicSolver(const std::string& backend, qp::DenseQpSettings qp, LexSettings s = {});
  // As above with level backends from a factory (fault injection in tests: e.g. a backend that reports
  // success with a non-finite or infeasible solution, which the caller's verification must catch).
  using BackendFactory = std::function<std::unique_ptr<qp::DenseQpBackend>()>;
  LexicographicSolver(BackendFactory factory, LexSettings s = {});
  ~LexicographicSolver();
  // The returned reference is valid until the next solve. After warm-up, and while the dimensions of the
  // hard set and of every level stay the same, a solve does not allocate (test_rt_allocation).
  // centre (optional, D-054): the regularization of each level's free directions, eps |Z^T (y - y_c)|^2, is centred at the
  // projection y_c = N^T (centre - zbar) of this point (e.g. the previous tick's solution) instead of at zbar (y_c = 0).
  // Each level's achieved rows are still preserved exactly, and the hard constraints are unchanged; only the choice
  // among a level's (near-)optimal points along directions no task determines changes.
  const LexInfo& solve(const Eigen::MatrixXd& E, const Eigen::VectorXd& e, const Eigen::MatrixXd& C, const Eigen::VectorXd& l,
                       const Eigen::VectorXd& u, const std::vector<WeightedRows>& levels, Eigen::VectorXd& z,
                       const Eigen::VectorXd* centre = nullptr);
  const qp::DenseQpBackend& backend() const { return *backend_; }
  LexSettings& settings() { return s_; }
  // Rows of level k: B_k (z_first - z) of the last solve (weighted residual units; zero without refinement).
  const Eigen::VectorXd& levelShift(std::size_t k) const;
  // Real-time preparation (D-045): size the phase-1 failure classification at the first level's dimensions of the
  // last solve (otherwise its workspace is created on the first failure tick).
  void prewarmClassification();
  // Fault injection (tests): the next n level-QP solves report failure.
  void injectFailures(int n) { inject_failures_ = n; }

 private:
  struct Level;  // per-level workspace (sizes persist across ticks)
  void classifyFirstLevelFailure(const Eigen::MatrixXd& Cn, const Eigen::VectorXd& lb, const Eigen::VectorXd& ub, LexInfo& info);
  std::unique_ptr<qp::DenseQpBackend> backend_;  // shared (first constructor) or null
  BackendFactory factory_;                         // per-level backends (other constructors)
  std::unique_ptr<qp::DenseQpBackend> phase1_;  // HPIPM, for failure classification
  LexSettings s_;
  Eigen::MatrixXd H1_, C1_;
  Eigen::VectorXd g1_, l1_, u1_, y1_, rown_;
  std::vector<std::unique_ptr<Level>> lv_;
  NullSpaceWork ns_eq_;
  int inject_failures_ = 0;
  Eigen::MatrixXd N0_;
  Eigen::VectorXd zbar_, eres_, Cz_;
  LexInfo info_;
};

// Null-space basis and minimum-norm particular solution of M x = b via column-pivoted QR of M^T.
// Returns the rank; N has orthonormal columns spanning null(M); x (if b and x given) is the minimum-norm
// least-squares solution (exact if consistent). With a workspace w nothing is allocated once sized.
int nullSpaceAndParticular(const Eigen::MatrixXd& M, const Eigen::VectorXd* b, double rank_tol, Eigen::MatrixXd& N, Eigen::VectorXd* x,
                           NullSpaceWork& w);
int nullSpaceAndParticular(const Eigen::MatrixXd& M, const Eigen::VectorXd& b, double rank_tol, Eigen::MatrixXd& N,
                           Eigen::VectorXd* x);  // convenience (allocates a workspace)

}  // namespace hc::wbc
