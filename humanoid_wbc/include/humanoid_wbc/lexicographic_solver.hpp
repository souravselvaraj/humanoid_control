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
  ~LexicographicSolver();
  // The returned reference is valid until the next solve. After warm-up, and while the dimensions of the
  // hard set and of every level stay the same, a solve does not allocate (test_rt_allocation).
  const LexInfo& solve(const Eigen::MatrixXd& E, const Eigen::VectorXd& e, const Eigen::MatrixXd& C, const Eigen::VectorXd& l,
                       const Eigen::VectorXd& u, const std::vector<WeightedRows>& levels, Eigen::VectorXd& z);
  const qp::DenseQpBackend& backend() const { return *backend_; }
  LexSettings& settings() { return s_; }

 private:
  struct Level;  // per-level workspace (sizes persist across ticks)
  void classifyFirstLevelFailure(const Eigen::MatrixXd& Cn, const Eigen::VectorXd& lb, const Eigen::VectorXd& ub, LexInfo& info);
  std::unique_ptr<qp::DenseQpBackend> backend_;  // shared (first constructor) or null
  std::string backend_name_;
  qp::DenseQpSettings qp_settings_;
  std::unique_ptr<qp::DenseQpBackend> phase1_;  // HPIPM, for failure classification
  LexSettings s_;
  Eigen::MatrixXd H1_, C1_;
  Eigen::VectorXd g1_, l1_, u1_, y1_, rown_;
  std::vector<std::unique_ptr<Level>> lv_;
  NullSpaceWork ns_eq_;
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
