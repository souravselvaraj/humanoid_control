// Decorator: solve a structure-preserving scaled copy of the QP with an inner backend (full or
// projected) and map the solution back (docs/MATHEMATICS.md §7). The caller's acceptance test (the
// independent KKT check on the original QP, in original units) is unchanged.
#pragma once

#include "humanoid_optimization/ocp/qp_scaling.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"

#include <memory>

namespace hc::qp {

class ScaledBackend : public OcpQpBackend {
 public:
  ScaledBackend(const std::vector<ocp::StageDims>& dims, std::unique_ptr<OcpQpBackend> inner,
                ocp::ScalingSettings settings = {});

  QpSolveInfo solve(const ocp::OcpQp& qp, ocp::OcpQpSolution& sol, const HpipmSettings& settings) override;
  void setWorkerPool(common::WorkerPool* pool) override { inner_->setWorkerPool(pool); }

  const ocp::ScalingInfo& lastScaling() const { return info_; }

 private:
  ocp::QpScaling scaling_;
  std::unique_ptr<OcpQpBackend> inner_;
  ocp::OcpQpSolution scaled_sol_;
  ocp::ScalingSettings settings_;
  ocp::ScalingInfo info_;
};

}  // namespace hc::qp
