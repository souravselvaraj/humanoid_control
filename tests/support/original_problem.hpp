// One judge for every option (O1, O2, O3): evaluates a trajectory on the ORIGINAL problem, in its own
// units, independently of any solver: dynamics defects, initial-state error, equality-row violation,
// inequality violation (from the constraint values h(x,u) of every active side), and the cost.
#pragma once

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace hc::test {

struct OriginalReport {
  double defect = 0.0, initial_state = 0.0, equality = 0.0, inequality = 0.0, cost = 0.0;
  double maxPrimal() const { return std::max({defect, initial_state, equality, inequality}); }
};

inline OriginalReport evaluateOriginal(const ocp::NonlinearOcp& p, const Eigen::VectorXd& x_init,
                                       const std::vector<Eigen::VectorXd>& xs, const std::vector<Eigen::VectorXd>& us) {
  OriginalReport r;
  const int N = p.horizon();
  Eigen::VectorXd d;
  p.difference(0, xs[0], x_init, d);
  r.initial_state = d.lpNorm<Eigen::Infinity>();
  const Eigen::VectorXd empty;
  for (int k = 0; k <= N; ++k) {
    const auto& st = p.structure(k);
    ocp::StageEvaluation e;
    e.allocate(st, k < N ? p.structure(k + 1).nxq : 0, k < N ? p.structure(k + 1).ndx : 0);
    const Eigen::VectorXd& u = k < N ? us[static_cast<std::size_t>(k)] : empty;
    p.evaluate(k, xs[static_cast<std::size_t>(k)], u, false, e);
    r.cost += e.cost;
    if (k < N) {
      p.difference(k + 1, xs[static_cast<std::size_t>(k + 1)], e.f, d);
      r.defect = std::max(r.defect, d.lpNorm<Eigen::Infinity>());
    }
    auto row = [&](double v, double lb, double ub, double ml, double mu) {
      if (ml != 0.0 && mu != 0.0 && lb == ub) { r.equality = std::max(r.equality, std::abs(v - lb)); return; }
      if (ml != 0.0) r.inequality = std::max(r.inequality, lb - v);
      if (mu != 0.0) r.inequality = std::max(r.inequality, v - ub);
    };
    for (std::size_t i = 0; i < st.idxbu.size(); ++i) {
      const auto ii = static_cast<Eigen::Index>(i);
      row(u(st.idxbu[i]), e.lbu(ii), e.ubu(ii), e.mask_lbu(ii), e.mask_ubu(ii));
    }
    for (Eigen::Index i = 0; i < e.xb.size(); ++i) row(e.xb(i), e.lbx(i), e.ubx(i), e.mask_lbx(i), e.mask_ubx(i));
    for (Eigen::Index i = 0; i < e.g.size(); ++i) row(e.g(i), e.lg(i), e.ug(i), e.mask_lg(i), e.mask_ug(i));
  }
  r.inequality = std::max(r.inequality, 0.0);
  return r;
}

}  // namespace hc::test
