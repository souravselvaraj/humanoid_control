// Elimination of input-dependent equality constraints from a structured OCP-QP (option O1;
// derivation and acceptance argument: docs/MATHEMATICS.md §6).
//
// Per stage k < N, with the full QP's masks and bounds:
//   - inactive rows (both sides masked) are removed;
//   - box-u equality rows (lbu == ubu, both sides active, not soft) fix their input (variable fixing);
//   - general equality rows with an input dependence are eliminated by a rank-revealing (column-pivoted
//     Householder) QR of their normalized input Jacobian: u = P u~ + K x + k;
//   - (numerically) dependent equality rows are classified as redundant (dropped; still verified on the
//     full QP by the caller), state equalities (kept exactly as equality rows), or inconsistent (error);
//   - every other active row is transformed into the reduced coordinates and kept.
// The reduced QP is exposed as StageViews with run-time dimensions; its solution is mapped back to the
// full QP's primal AND dual variables by recover(), so the independent KktChecker can certify the
// result in the original coordinates. No heap allocation after construction.
#pragma once

#include "humanoid_optimization/ocp/ocp_qp.hpp"

#include <Eigen/QR>

#include <vector>

namespace hc::common {
class WorkerPool;
}  // namespace hc::common

namespace hc::ocp {

struct ProjectionSettings {
  // tau: equality row j of the pivoted QR is independent if |R_jj| > rank_tol * |R_00| (rows normalized
  // to unit norm). Bounds the amplification |K| <= 1 / (rank_tol |R_00|) introduced by the elimination.
  // A dependent row whose reduced coefficients (its distance from the span of the selected rows) are
  // also <= rank_tol is numerically redundant; otherwise it is a state equality and kept exactly.
  double rank_tol = 1e-6;
  // A numerically redundant row is dropped if its reduced constant is <= redundancy_tol (unit row) and
  // reported as inconsistent otherwise. Dropped rows are verified on the full QP by the caller.
  double redundancy_tol = 1e-6;
};

enum class ProjectionStatus {
  Ok,
  Inconsistent,  // contradictory equalities (or an input fixed outside its own bounds): no solution
  Unsupported,   // structure not handled (an input fixed by two rows)
};
const char* toString(ProjectionStatus status);

struct ProjectionInfo {
  ProjectionStatus status = ProjectionStatus::Ok;
  int stage = -1;          // first stage with status != Ok
  int fixed_inputs = 0;    // eliminated by variable fixing (sum over stages)
  int projected_rows = 0;  // general equality rows eliminated by projection (sum of ranks)
  int redundant_rows = 0;  // dependent, consistent: dropped (the caller verifies them on the full QP)
  int state_rows = 0;      // dependent rows kept as equality rows of the reduced QP
  int removed_rows = 0;    // inactive rows removed
  int reduced_nu = 0;      // sum over stages of the reduced input dimension
  double max_gain = 0.0;   // max |K_ij| (amplification diagnostic)
};

class EqualityProjection {
 public:
  explicit EqualityProjection(const std::vector<StageDims>& dims);
  ~EqualityProjection();
  EqualityProjection(const EqualityProjection&) = delete;
  EqualityProjection& operator=(const EqualityProjection&) = delete;

  // Largest reduced dimensions that can occur (a backend constructed with them can hold any reduced QP).
  const std::vector<StageDims>& reducedCapacity() const { return capacity_; }

  // Builds the reduced QP of `qp` (which must have the construction dimensions). On status != Ok the
  // reduced QP is not valid and must not be solved.
  ProjectionInfo project(const OcpQp& qp, const ProjectionSettings& settings);

  // Reduced QP and its solution storage (valid after a successful project()).
  const std::vector<StageView>& stages() const { return views_; }
  const std::vector<SolutionView>& solution() const { return sol_views_; }
  const Eigen::VectorXd& x0() const;

  // Maps a primal guess of the full QP (x, u, soft slacks) into the reduced solution storage.
  void setWarmStart(const OcpQp& qp, const OcpQpSolution& full);
  // Multiplier guess of the full QP mapped to the reduced one (after project() and setWarmStart(); D-059).
  void setDualWarmStart(const OcpQpSolution& full);
  // Maps the reduced solution back to the full QP: primal, dynamics multipliers, row multipliers, soft
  // slacks, and the multipliers of eliminated (fixed and projected) equality rows.
  void recover(const OcpQp& qp, OcpQpSolution& full);
  // Stage-local work of project() and recover() on a worker pool (D-053; non-owning; nullptr: serial). Results are
  // identical to the serial loop: stages write only their own storage; counters are reduced afterwards in stage order.
  void setWorkerPool(common::WorkerPool* pool) { pool_ = pool; }

 private:
  struct Stage;
  ProjectionInfo projectStage(int k, const OcpQp& qp, double tau, double tau_red);
  void recoverStage(std::size_t k, const OcpQp& qp, OcpQpSolution& full);
  std::vector<Stage> st_;
  std::vector<ProjectionInfo> stage_info_;
  common::WorkerPool* pool_ = nullptr;
  std::vector<StageDims> capacity_;
  std::vector<StageView> views_;
  std::vector<SolutionView> sol_views_;
};

}  // namespace hc::ocp
