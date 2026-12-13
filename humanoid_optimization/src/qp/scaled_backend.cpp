#include "humanoid_optimization/qp/scaled_backend.hpp"

#include <chrono>
#include <stdexcept>

namespace hc::qp {

namespace {
using Clock = std::chrono::steady_clock;
double usSince(Clock::time_point t0) { return std::chrono::duration<double, std::micro>(Clock::now() - t0).count(); }
}  // namespace

ScaledBackend::ScaledBackend(const std::vector<ocp::StageDims>& dims, std::unique_ptr<OcpQpBackend> inner,
                             ocp::ScalingSettings settings)
    : scaling_(dims), inner_(std::move(inner)), scaled_sol_(dims), settings_(settings) {
  if (!inner_) throw std::invalid_argument("ScaledBackend: inner backend required");
}

QpSolveInfo ScaledBackend::solve(const ocp::OcpQp& qp, ocp::OcpQpSolution& sol, const HpipmSettings& settings) {
  auto t = Clock::now();
  info_ = scaling_.compute(qp, settings_);
  if (settings.warm_start != WarmStart::None) scaling_.scaleWarmStart(sol, scaled_sol_);
  const double scale_us = usSince(t);
  QpSolveInfo info = inner_->solve(scaling_.scaled(), scaled_sol_, settings);
  info.scale_us = scale_us;
  if (info.status == QpStatus::InvalidInput || info.status == QpStatus::DimensionMismatch) return info;
  t = Clock::now();
  scaling_.unscale(scaled_sol_, sol);
  info.scale_us += usSince(t);
  return info;
}

}  // namespace hc::qp
