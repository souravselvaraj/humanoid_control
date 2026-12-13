// O3 REFERENCE (benchmark only, not an architecture): every active inequality side of an inner problem
// is replaced by a relaxed logarithmic barrier cost (Hauser & Saccon 2006; OCS2 RelaxedBarrierPenalty),
// equality rows stay hard. For h >= 0:
//   B(h) = -mu log h                                        h >  delta
//        = mu (-log delta + 1/2 ((h - 2 delta)/delta)^2 - 1/2)  h <= delta  (C2 quadratic extension)
// Gauss-Newton: gradient B'(h) dh, Hessian B''(h) dh dh^T. The relaxed sides are masked out, so with
// QpStrategy::ProjectEqualities the QP has no inequality rows (one Riccati, as in OCS2's SQP).
// Penalty convergence says nothing about hard feasibility: report violations of the INNER problem's
// rows (test::evaluateOriginal), never of this one.
#pragma once

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"

#include <cmath>
#include <functional>
#include <vector>

namespace hc::test {

struct RelaxedBarrierSettings {
  RelaxedBarrierSettings(double mu_ = 0.1, double delta_ = 5.0) : mu(mu_), delta(delta_) {}  // NOLINT
  double mu;     // OCS2 default inequalityConstraintMu 0.1 (legged_control, wb_humanoid_mpc)
  double delta;  // OCS2 default inequalityConstraintDelta 5.0 (units of the constraint row!)
  // Optional per-row parameters (kind 'u' input box, 'x' state box, 'g' general row; row index within
  // its kind). Returns false to use (mu, delta).
  std::function<bool(int k, char kind, int row, double& mu, double& delta)> per_row;
};

class RelaxedBarrierOcp final : public ocp::NonlinearOcp {
 public:
  RelaxedBarrierOcp(const ocp::NonlinearOcp& inner, RelaxedBarrierSettings s) : inner_(inner), s_(s) {
    for (int k = 0; k <= inner.horizon(); ++k) {
      const auto& st = inner.structure(k);
      w_.push_back(Eigen::VectorXd::Zero(st.ng));
      c_.push_back(Eigen::VectorXd::Zero(st.ng));
      wgu_.push_back(Eigen::MatrixXd::Zero(st.ng, st.nu));
      wgx_.push_back(Eigen::MatrixXd::Zero(st.ng, st.ndx));
    }
  }

  int horizon() const override { return inner_.horizon(); }
  const ocp::NlpStageStructure& structure(int k) const override { return inner_.structure(k); }
  void integrate(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& dx, Eigen::VectorXd& out) const override {
    inner_.integrate(k, x, dx, out);
  }
  void difference(int k, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::VectorXd& dx) const override {
    inner_.difference(k, x0, x1, dx);
  }
  void differenceJacobian(int k, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::MatrixXd& J) const override {
    inner_.differenceJacobian(k, x0, x1, J);
  }

  void evaluate(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u, bool derivatives,
                ocp::StageEvaluation& e) const override {
    // Inner problems may rely on the allocate() defaults (all sides active) and write only the masks
    // they change; this decorator clears masks in place, so restore the defaults first.
    for (auto* m : {&e.mask_lbu, &e.mask_ubu, &e.mask_lbx, &e.mask_ubx, &e.mask_lg, &e.mask_ug}) m->setOnes();
    inner_.evaluate(k, x, u, derivatives, e);
    const auto& st = inner_.structure(k);
    const auto ks = static_cast<std::size_t>(k);
    const int nbu = static_cast<int>(st.idxbu.size()), nbx = static_cast<int>(st.idxbx.size());
    auto relax = [&](char kind, int row, double v, double lb, double ub, double& mlb, double& mub, double& d1, double& d2) {
      // Returns the barrier value; d1 = dB/dv, d2 = d2B/dv2 (sum over the active sides).
      d1 = d2 = 0.0;
      if (mlb != 0.0 && mub != 0.0 && lb == ub) return 0.0;  // equality: stays hard
      double mu = s_.mu, dl = s_.delta;
      if (s_.per_row && !s_.per_row(k, kind, row, mu, dl)) { mu = s_.mu; dl = s_.delta; }
      double value = 0.0;
      if (mlb != 0.0) { value += barrier(v - lb, &d1, &d2, 1.0, mu, dl); mlb = 0.0; }
      if (mub != 0.0) { value += barrier(ub - v, &d1, &d2, -1.0, mu, dl); mub = 0.0; }
      return value;
    };
    for (int i = 0; i < nbu; ++i) {
      const int j = st.idxbu[static_cast<std::size_t>(i)];
      double d1, d2;
      e.cost += relax('u', i, u(j), e.lbu(i), e.ubu(i), e.mask_lbu(i), e.mask_ubu(i), d1, d2);
      if (derivatives) { e.gu(j) += d1; e.Huu(j, j) += d2; }
    }
    for (int i = 0; i < nbx; ++i) {
      const int j = st.idxbx[static_cast<std::size_t>(i)];
      double d1, d2;
      e.cost += relax('x', i, e.xb(i), e.lbx(i), e.ubx(i), e.mask_lbx(i), e.mask_ubx(i), d1, d2);
      if (derivatives) { e.gx(j) += d1; e.Hxx(j, j) += d2; }
    }
    if (st.ng == 0) return;
    Eigen::VectorXd& w = w_[ks];
    Eigen::VectorXd& c = c_[ks];
    for (int i = 0; i < st.ng; ++i) {
      double d1, d2;
      e.cost += relax('g', i, e.g(i), e.lg(i), e.ug(i), e.mask_lg(i), e.mask_ug(i), d1, d2);
      c(i) = d1;
      w(i) = d2;
    }
    if (!derivatives) return;
    // Gauss-Newton: H += G' diag(B'') G, g += G' B' for the general rows (G = [Gu Gx]).
    wgu_[ks].noalias() = w.asDiagonal() * e.Gu;
    wgx_[ks].noalias() = w.asDiagonal() * e.Gx;
    if (st.nu > 0) {
      e.Huu.noalias() += e.Gu.transpose() * wgu_[ks];
      e.Hux.noalias() += e.Gu.transpose() * wgx_[ks];
      e.gu.noalias() += e.Gu.transpose() * c;
    }
    e.Hxx.noalias() += e.Gx.transpose() * wgx_[ks];
    e.gx.noalias() += e.Gx.transpose() * c;
  }

 private:
  // Adds dB/dv and d2B/dv2 for h = sgn * (v - bound) and returns B(h).
  static double barrier(double h, double* d1, double* d2, double sgn, double mu, double dl) {
    if (h > dl) {
      *d1 += sgn * (-mu / h);
      *d2 += mu / (h * h);
      return -mu * std::log(h);
    }
    const double z = (h - 2.0 * dl) / dl;
    *d1 += sgn * mu * z / dl;
    *d2 += mu / (dl * dl);
    return mu * (-std::log(dl) + 0.5 * z * z - 0.5);
  }

  const ocp::NonlinearOcp& inner_;
  RelaxedBarrierSettings s_;
  mutable std::vector<Eigen::VectorXd> w_, c_;
  mutable std::vector<Eigen::MatrixXd> wgu_, wgx_;
};

}  // namespace hc::test
