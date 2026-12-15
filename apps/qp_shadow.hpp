// Shadow comparison of QP initialisations (D-059; diagnostics, lockstep): every QP of a closed-loop MPC run is solved again
// by each variant, with its own solver and the same tolerances; the closed loop uses the reference solution only. The
// guess of a variant is the previous reference solution: the same request's previous SQP iteration, or the last request's
// solution shifted by the elapsed stages (stage k takes stage k + n: the same absolute time, hence the same contact mode
// unless the schedule changed; a row activated since has a zero multiplier guess).
#pragma once

#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/qp/projected_hpipm_solver.hpp"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace hc::apps {

class QpShadow {
 public:
  struct Variant {
    std::string name;
    qp::HpipmSettings s;
    bool first = true, next = true;  // used on a request's first QP / on later SQP iterations (else: cold)
    std::unique_ptr<qp::ProjectedHpipmSolver> solver;
    std::unique_ptr<ocp::OcpQpSolution> sol;
  };

  QpShadow(const ocp::OcpQp& shape, std::FILE* f, int iter_max) : f_(f), prev_(shape.allDims()), guess_(shape.allDims()), checker_(shape.allDims()) {
    auto add = [&](const std::string& name, qp::WarmStart w, double mu, double mu0) {
      Variant v;
      v.name = name;
      v.s.iter_max = iter_max;
      v.s.warm_start = w;
      v.s.warm_mu = mu;
      v.s.mu0 = mu0;
      v.solver = std::make_unique<qp::ProjectedHpipmSolver>(shape.allDims(), qp::HpipmMode::Balance, iter_max);
      v.sol = std::make_unique<ocp::OcpQpSolution>(shape.allDims());
      v_.push_back(std::move(v));
    };
    add("cold", qp::WarmStart::None, 0, 0);
    for (double m : {1.0, 1e-1, 1e-2}) add("cold_mu0=" + fmt(m), qp::WarmStart::None, 0, m);
    add("primal", qp::WarmStart::Primal, 0, 0);
    add("primal_mu0=0.1", qp::WarmStart::Primal, 0, 1e-1);
    for (double m : {1.0, 1e-1, 1e-2, 1e-3, 1e-4, 1e-5}) add("central_mu=" + fmt(m), qp::WarmStart::CentralPath, m, 0);
    std::fprintf(f_, "t,it,shift,modes_changed,variant,status,iterations,solve_us,accepted,res_stat,res_primal,res_comp,dz_rel,ref_iterations,ref_solve_us\n");
  }

  void beginRequest(double t, double dt) {
    shift_ = have_ ? static_cast<int>(std::lround((t - t_) / dt)) : -1;
    t_ = t;
    dt_ = dt;
  }

  void onQp(const ocp::OcpQp& qp, const ocp::OcpQpSolution& ref, const qp::QpSolveInfo& ri, int it) {
    const int N = qp.horizon();
    const bool usable = have_ && shift_ >= 0 && shift_ < N;
    int changed = 0;
    if (usable) {
      const int n = it == 0 ? shift_ : 0;
      for (int k = 0; k <= N; ++k) {
        const auto ks = static_cast<std::size_t>(k), kn = static_cast<std::size_t>(std::min(k + n, N));
        auto take = [&](std::vector<Eigen::VectorXd>& g, const std::vector<Eigen::VectorXd>& p) {
          if (ks < g.size()) g[ks] = kn < p.size() && p[kn].size() == g[ks].size() ? p[kn] : p[ks];
        };
        take(guess_.lam_lbu, prev_.lam_lbu); take(guess_.lam_ubu, prev_.lam_ubu);
        take(guess_.lam_lbx, prev_.lam_lbx); take(guess_.lam_ubx, prev_.lam_ubx);
        take(guess_.lam_lg, prev_.lam_lg); take(guess_.lam_ug, prev_.lam_ug);
        take(guess_.lam_ls, prev_.lam_ls); take(guess_.lam_us, prev_.lam_us);
        take(guess_.sl, prev_.sl); take(guess_.su, prev_.su);
        if (k < N) guess_.pi[ks] = prev_.pi[static_cast<std::size_t>(std::min(k + n, N - 1))];
        guess_.x[ks].setZero();  // the QP's variables are steps from the (shifted) trajectory: the primal guess is zero
        guess_.u[ks].setZero();
        if (masks_.size() > kn && it == 0) changed += masks_[kn] != maskOf(qp.stage(k));
      }
    }
    for (std::size_t j = 0; j < v_.size(); ++j) {  // rotating order: no variant always runs on a warm or a cold cache
      Variant& v = v_[(j + count_) % v_.size()];
      qp::HpipmSettings s = v.s;
      if (!usable) s.warm_start = qp::WarmStart::None;
      copy(guess_, *v.sol);
      const qp::QpSolveInfo i = v.solver->solve(qp, *v.sol, s);
      const ocp::KktResiduals r = checker_.compute(qp, *v.sol, 1e-9);
      const bool ok = i.status == qp::QpStatus::Success && satisfies(r, ocp::KktTolerances{1e-6, 1e-7, 1e-8, 1e-6});
      double d = 0.0, m = 0.0;
      for (int k = 0; k <= N; ++k) {
        const auto ks = static_cast<std::size_t>(k);
        d = std::max(d, (v.sol->x[ks] - ref.x[ks]).lpNorm<Eigen::Infinity>());
        m = std::max(m, ref.x[ks].lpNorm<Eigen::Infinity>());
        if (ref.u[ks].size() > 0) {
          d = std::max(d, (v.sol->u[ks] - ref.u[ks]).lpNorm<Eigen::Infinity>());
          m = std::max(m, ref.u[ks].lpNorm<Eigen::Infinity>());
        }
      }
      std::fprintf(f_, "%.3f,%d,%d,%d,%s,%s,%d,%.1f,%d,%.2e,%.2e,%.2e,%.2e,%d,%.1f\n", t_, it, usable ? shift_ : -1, changed, v.name.c_str(),
                   qp::toString(i.status), i.iterations, i.solve_us, ok, r.stationarity, r.maxPrimal(), r.complementarity, d / std::max(m, 1e-9),
                   ri.iterations, ri.solve_us);
    }
    ++count_;
    copy(ref, prev_);
    have_ = ri.status == qp::QpStatus::Success;
    masks_.resize(static_cast<std::size_t>(N + 1));
    for (int k = 0; k <= N; ++k) masks_[static_cast<std::size_t>(k)] = maskOf(qp.stage(k));
  }

 private:
  static std::string fmt(double v) {
    char b[16];
    std::snprintf(b, sizeof b, "%.0e", v);
    return b;
  }
  static std::vector<char> maskOf(const ocp::StageQp& s) {
    std::vector<char> m;
    for (const auto* v : {&s.mask_lbu, &s.mask_ubu, &s.mask_lbx, &s.mask_ubx, &s.mask_lg, &s.mask_ug})
      for (Eigen::Index i = 0; i < v->size(); ++i) m.push_back((*v)(i) != 0.0);
    return m;
  }
  static void copy(const ocp::OcpQpSolution& a, ocp::OcpQpSolution& b) { b = a; }
  std::FILE* f_;
  std::vector<Variant> v_;
  ocp::OcpQpSolution prev_, guess_;
  ocp::KktChecker checker_;
  std::vector<std::vector<char>> masks_;
  bool have_ = false;
  double t_ = 0.0, dt_ = 0.02;
  int shift_ = -1;
  std::size_t count_ = 0;
};

}  // namespace hc::apps
