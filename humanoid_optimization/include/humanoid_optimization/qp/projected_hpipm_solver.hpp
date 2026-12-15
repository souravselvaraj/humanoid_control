// Option O1: HPIPM on the reduced QP obtained by eliminating equalities (ocp::EqualityProjection),
// with the solution mapped back to the full QP (primal and dual). docs/MATHEMATICS.md §6.
//
// - The reduced dimensions change with the contact mode; HPIPM is re-created in place in memory sized
//   at construction for the largest reduced QP (no heap allocation in solve()).
// - Warm start: None, Primal or CentralPath (the guess of the full QP is mapped on every solve; the multipliers of
//   eliminated equalities are not part of the reduced problem and need no guess). PrimalDual is rejected
//   (InvalidInput), see D-015.
// - Inconsistent equalities detected by the projection: status InconsistentEquality, HPIPM not called.
// - Acceptance of the returned solution is the caller's job (independent KKT check on the FULL QP).
#pragma once

#include "humanoid_optimization/ocp/equality_projection.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"

namespace hc::qp {

class ProjectedHpipmSolver : public OcpQpBackend {
 public:
  ProjectedHpipmSolver(const std::vector<ocp::StageDims>& dims, HpipmMode mode = HpipmMode::Balance,
                       int iteration_cap = 100, ocp::ProjectionSettings projection = {});

  QpSolveInfo solve(const ocp::OcpQp& qp, ocp::OcpQpSolution& sol, const HpipmSettings& settings) override;
  // Projection and recovery are stage-local; the HPIPM solve itself is sequential (Riccati recursion) (D-053).
  void setWorkerPool(common::WorkerPool* pool) override { projection_.setWorkerPool(pool); }

  const ocp::ProjectionInfo& lastProjection() const { return info_; }
  const ocp::EqualityProjection& projection() const { return projection_; }
  const HpipmOcpSolver& hpipm() const { return hpipm_; }

 private:
  ocp::EqualityProjection projection_;
  HpipmOcpSolver hpipm_;
  ocp::ProjectionSettings settings_;
  ocp::ProjectionInfo info_;
};

}  // namespace hc::qp
