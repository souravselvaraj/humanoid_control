#include "humanoid_optimization/qp/projected_hpipm_solver.hpp"

#include <chrono>

namespace hc::qp {

namespace {
using Clock = std::chrono::steady_clock;
double usSince(Clock::time_point t0) { return std::chrono::duration<double, std::micro>(Clock::now() - t0).count(); }
}  // namespace

ProjectedHpipmSolver::ProjectedHpipmSolver(const std::vector<ocp::StageDims>& dims, HpipmMode mode, int iteration_cap,
                                           ocp::ProjectionSettings projection)
    : projection_(dims), hpipm_(projection_.reducedCapacity(), mode, iteration_cap), settings_(projection) {}

QpSolveInfo ProjectedHpipmSolver::solve(const ocp::OcpQp& qp, ocp::OcpQpSolution& sol, const HpipmSettings& settings) {
  QpSolveInfo info;
  if (settings.warm_start == WarmStart::PrimalDual) {
    info.status = QpStatus::InvalidInput;
    return info;
  }
  auto t = Clock::now();
  info_ = projection_.project(qp, settings_);
  if (info_.status != ocp::ProjectionStatus::Ok) {
    info.project_us = usSince(t);
    info.status = info_.status == ocp::ProjectionStatus::Inconsistent ? QpStatus::InconsistentEquality
                                                                      : QpStatus::DimensionMismatch;
    return info;
  }
  if (settings.warm_start == WarmStart::Primal || settings.warm_start == WarmStart::CentralPath) projection_.setWarmStart(qp, sol);
  if (settings.warm_start == WarmStart::CentralPath) projection_.setDualWarmStart(sol);
  const double project_us = usSince(t);
  info = hpipm_.solve(projection_.stages(), qp.x0(), projection_.solution(), settings);
  info.project_us = project_us;
  if (info.status == QpStatus::InvalidInput || info.status == QpStatus::DimensionMismatch) return info;
  t = Clock::now();
  projection_.recover(qp, sol);
  info.recover_us = usSince(t);
  return info;
}

}  // namespace hc::qp
