// Structured optimal-control QP (backend-neutral) and an independent KKT checker.
//
// Problem (stages k = 0..N, z_k = [u_k; x_k]):
//   min  sum_k 1/2 [u;x]'[R S; S' Q][u;x] + r'u + q'x  (+ soft-slack penalties)
//   s.t. x_{k+1} = A_k x_k + B_k u_k + b_k
//        x_0 = x0()                                           (eliminated by the solver)
//        lbu <= u[idxbu] <= ubu,  lbx <= x[idxbx] <= ubx,  lg <= C x + D u <= ug
// Every constraint side has an activation mask (1 = active, 0 = inactive). A row with both sides
// active and lb == ub is an equality. Masks allow contact-mode changes without changing any
// dimension or reallocating memory. Conventions and residual definitions: docs/MATHEMATICS.md §3.
#pragma once

#include <Eigen/Core>

#include <string>
#include <vector>

namespace hc::common {
class WorkerPool;
}  // namespace hc::common

namespace hc::ocp {

using Eigen::MatrixXd;
using Eigen::VectorXd;

// Fixed dimensions of one stage. Changing them requires constructing a new problem and solver.
struct StageDims {
  int nx = 0;   // state (tangent) dimension of stage k
  int nu = 0;   // input dimension (must be 0 at the terminal stage)
  int nbu = 0;  // box-constrained input components
  int nbx = 0;  // box-constrained state components (must be 0 at stage 0: x0 is eliminated)
  int ng = 0;   // general constraint rows
  int ns = 0;   // softened rows
};

struct StageQp {
  // Dynamics to stage k+1 (empty at the terminal stage).
  MatrixXd A, B;
  VectorXd b;
  // Cost. S is nu x nx.
  MatrixXd Q, S, R;
  VectorXd q, r;
  // Box constraints (indices are fixed per stage; values and masks may change between solves).
  std::vector<int> idxbu, idxbx;
  VectorXd lbu, ubu, lbx, ubx;
  // General constraints lg <= C x + D u <= ug.
  MatrixXd C, D;
  VectorXd lg, ug;
  // Activation masks, one entry per row side (values 0 or 1).
  VectorXd mask_lbu, mask_ubu, mask_lbx, mask_ubx, mask_lg, mask_ug;
  // Soft rows. idxs[j] indexes the constraint list [box-u rows | box-x rows | general rows].
  // Row j is relaxed to lb - sl_j <= v <= ub + su_j with sl, su >= 0 and cost
  // 1/2 Zl sl^2 + zl sl + 1/2 Zu su^2 + zu su (exact L1 penalty when Z = 0).
  std::vector<int> idxs;
  VectorXd Zl, Zu, zl, zu;
};

class OcpQp {
 public:
  explicit OcpQp(std::vector<StageDims> dims);

  int horizon() const { return static_cast<int>(dims_.size()) - 1; }  // N
  const StageDims& dims(int k) const { return dims_[static_cast<std::size_t>(k)]; }
  const std::vector<StageDims>& allDims() const { return dims_; }
  StageQp& stage(int k) { return stages_[static_cast<std::size_t>(k)]; }
  const StageQp& stage(int k) const { return stages_[static_cast<std::size_t>(k)]; }
  // Fixed initial state x_0.
  VectorXd& x0() { return x0_; }
  const VectorXd& x0() const { return x0_; }

  // Size and index checks (empty string if valid). Does not check finiteness or bound ordering.
  std::string validateStructure() const;

 private:
  std::vector<StageDims> dims_;
  std::vector<StageQp> stages_;
  VectorXd x0_;
};

struct OcpQpSolution {
  explicit OcpQpSolution(const std::vector<StageDims>& dims);
  void setZero();

  std::vector<VectorXd> x, u;
  std::vector<VectorXd> pi;                                    // size N: multipliers of dynamics k -> k+1
  std::vector<VectorXd> lam_lbu, lam_ubu, lam_lbx, lam_ubx;    // box multipliers (>= 0 on active sides)
  std::vector<VectorXd> lam_lg, lam_ug;                        // general-row multipliers
  std::vector<VectorXd> sl, su, lam_ls, lam_us;                // soft slacks and their bound multipliers
};

// Non-owning views with run-time dimensions, used to hand a QP whose dimensions change between solves
// (the reduced QP of EqualityProjection) to a backend without allocating. Arrays are contiguous and
// column-major with the layout, sign conventions and mask semantics of StageQp / OcpQpSolution; a
// pointer may be null only if the corresponding array is empty. Views are valid as long as the
// owning storage is neither destroyed nor resized.
struct StageView {
  StageDims dims;
  int nx_next = 0;  // rows of A, B, b (0 at the terminal stage)
  const double *A = nullptr, *B = nullptr, *b = nullptr;
  const double *Q = nullptr, *S = nullptr, *R = nullptr, *q = nullptr, *r = nullptr;
  const int *idxbu = nullptr, *idxbx = nullptr;
  const double *lbu = nullptr, *ubu = nullptr, *lbx = nullptr, *ubx = nullptr;
  const double *mask_lbu = nullptr, *mask_ubu = nullptr, *mask_lbx = nullptr, *mask_ubx = nullptr;
  const double *C = nullptr, *D = nullptr, *lg = nullptr, *ug = nullptr, *mask_lg = nullptr, *mask_ug = nullptr;
  const int* idxs = nullptr;
  const double *Zl = nullptr, *Zu = nullptr, *zl = nullptr, *zu = nullptr;
};

struct SolutionView {
  double *x = nullptr, *u = nullptr, *pi = nullptr;
  double *lam_lbu = nullptr, *lam_ubu = nullptr, *lam_lbx = nullptr, *lam_ubx = nullptr;
  double *lam_lg = nullptr, *lam_ug = nullptr;
  double *sl = nullptr, *su = nullptr, *lam_ls = nullptr, *lam_us = nullptr;
};

// Views of stage k of an OcpQp / OcpQpSolution (no copies).
StageView makeStageView(const OcpQp& qp, int k);
SolutionView makeSolutionView(OcpQpSolution& sol, int k);

struct KktResiduals {
  double stationarity = 0.0;     // max |dL/dz| (excluding the eliminated x0)
  double dynamics = 0.0;         // max |A x + B u + b - x_next|
  double initial_state = 0.0;    // max |x_0 - x0()|
  double equality = 0.0;         // max |v - lb| over equality rows (both sides active, lb == ub)
  double primal = 0.0;           // max violation of active inequality sides and slack signs
  double dual = 0.0;             // max negative part of multipliers on active inequality sides
  double complementarity = 0.0;  // max |lambda * slack| on active inequality sides
  double objective = 0.0;
  bool finite = true;
  // Only with KktChecker::setComputeStationarityScale(true): max over the stationarity components of
  // the sum of the absolute values of their terms (the magnitude that bounds its rounding error).
  double stationarity_scale = 0.0;

  double maxPrimal() const;  // max of dynamics, initial_state, equality, primal
};

struct KktTolerances {
  double stationarity = 1e-6;
  double primal = 1e-8;   // applies to dynamics, initial state, equality and inequality residuals
  double dual = 1e-8;
  double complementarity = 1e-6;
};

// Independent evaluation of the QP optimality conditions from (qp, sol). See MATHEMATICS.md §3.
// Uses only the problem data and the returned primal/dual variables (never solver internals).
// The checker does not allocate after construction, so it can run inside the SQP loop.
// `equality_tol`: a row with both sides active is an equality if |ub - lb| <= equality_tol.
class KktChecker {
 public:
  explicit KktChecker(const std::vector<StageDims>& dims);
  KktResiduals compute(const OcpQp& qp, const OcpQpSolution& sol, double equality_tol = 0.0);
  void setComputeStationarityScale(bool on) { with_scale_ = on; }
  // Stages on a worker pool (D-053; non-owning; nullptr: serial). Residual maxima are identical to the serial loop.
  void setWorkerPool(common::WorkerPool* pool) { pool_ = pool; }

 private:
  void computeStage(int k, const OcpQp& qp, const OcpQpSolution& sol, double equality_tol, KktResiduals& res);
  std::vector<KktResiduals> stage_res_;
  common::WorkerPool* pool_ = nullptr;
  std::vector<VectorXd> gu_, gx_;  // per-stage gradient scratch
  std::vector<VectorXd> au_, ax_;  // per-stage |term| sums (stationarity scale)
  bool with_scale_ = false;
};

// Equality-row compression for contact switching. HPIPM's interior point does not converge when the
// active equality rows of a stage are (nearly) linearly dependent: the split of the multipliers between
// dependent rows is undetermined and diverges (M1 measurement, docs/DECISIONS.md D-012). This routine
// finds, per stage, the active general equality rows (both sides active, lg == ug) that are dependent
// on the others -- column-pivoted QR of [C D]^T restricted to those rows, rank threshold
// |R_ii| <= rel_tol * |R_00| -- and deactivates them through the masks (no dimension change).
// A dropped row is only redundant if it is consistent with the kept rows: callers must check
// `equalityResidual` of the dropped rows on the solution. Allocates (not for real-time loops yet).
struct DroppedRow {
  int stage;
  int row;
};
std::vector<DroppedRow> maskDependentEqualityRows(OcpQp& qp, double rel_tol = 1e-6);
// |C x + D u - lg| of one general row at the given solution.
double equalityResidual(const OcpQp& qp, const OcpQpSolution& sol, const DroppedRow& row);

// Convenience wrapper (allocates a checker; for tests and offline use).
KktResiduals computeKktResiduals(const OcpQp& qp, const OcpQpSolution& sol, double equality_tol = 0.0);
bool satisfies(const KktResiduals& residuals, const KktTolerances& tol);

}  // namespace hc::ocp
