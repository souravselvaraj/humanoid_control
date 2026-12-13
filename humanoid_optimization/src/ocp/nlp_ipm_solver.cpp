#include "humanoid_optimization/ocp/nlp_ipm_solver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hc::ocp {

namespace {

using Clock = std::chrono::steady_clock;
double usSince(Clock::time_point t0) { return std::chrono::duration<double, std::micro>(Clock::now() - t0).count(); }

struct RowValue {
  double v, lb, ub, mlb, mub;
  bool equality() const { return mlb != 0.0 && mub != 0.0 && lb == ub; }
};

// Row `row` of stage k in the order [box-u | box-x | general].
RowValue rowValue(const NlpStageStructure& st, const StageEvaluation& e, const VectorXd& u, int row) {
  const int nbu = static_cast<int>(st.idxbu.size()), nbx = static_cast<int>(st.idxbx.size());
  if (row < nbu) return {u(st.idxbu[static_cast<std::size_t>(row)]), e.lbu(row), e.ubu(row), e.mask_lbu(row), e.mask_ubu(row)};
  if (row < nbu + nbx) {
    const int i = row - nbu;
    return {e.xb(i), e.lbx(i), e.ubx(i), e.mask_lbx(i), e.mask_ubx(i)};
  }
  const int i = row - nbu - nbx;
  return {e.g(i), e.lg(i), e.ug(i), e.mask_lg(i), e.mask_ug(i)};
}

std::vector<StageDims> makeDims(const NonlinearOcp& p) {
  const int N = p.horizon();
  if (N < 1) throw std::invalid_argument("NlpIpmSolver: horizon must be >= 1");
  std::vector<StageDims> dims(static_cast<std::size_t>(N + 1));
  for (int k = 0; k <= N; ++k) {
    const NlpStageStructure& s = p.structure(k);
    if (k == 0 && !s.idxbx.empty()) throw std::invalid_argument("NlpIpmSolver: no state boxes at stage 0");
    if (k == N && s.nu != 0) throw std::invalid_argument("NlpIpmSolver: terminal stage must have nu == 0");
    dims[static_cast<std::size_t>(k)] = {s.ndx, s.nu, static_cast<int>(s.idxbu.size()),
                                         static_cast<int>(s.idxbx.size()), s.ng, 0};
  }
  return dims;
}

}  // namespace

const char* toString(IpmStatus status) {
  switch (status) {
    case IpmStatus::Converged: return "Converged";
    case IpmStatus::IterationLimit: return "IterationLimit";
    case IpmStatus::StepFailure: return "StepFailure";
    case IpmStatus::LineSearchFailure: return "LineSearchFailure";
    case IpmStatus::EvaluationFailure: return "EvaluationFailure";
    case IpmStatus::InvalidInput: return "InvalidInput";
    case IpmStatus::Unsupported: return "Unsupported";
  }
  return "Unknown";
}

NlpIpmSolver::NlpIpmSolver(const NonlinearOcp& problem, int max_iterations_cap, ProjectionSettings projection)
    : problem_(problem),
      N_(problem.horizon()),
      max_iterations_cap_(max_iterations_cap),
      dims_(makeDims(problem)),
      qp_(dims_),
      cqp_(dims_),
      csol_(dims_),
      res_sol_(dims_),
      backend_(dims_, qp::HpipmMode::Balance, 100, projection),
      checker_(dims_),
      step_checker_(dims_) {
  step_checker_.setComputeStationarityScale(true);
  const auto n = static_cast<std::size_t>(N_ + 1);
  evals_.resize(n); evals_trial_.resize(n);
  xs_trial_.resize(n); us_trial_.resize(n); defect_.resize(n); tangent_.resize(n); jac_.resize(n);
  for (auto* v : {&s_, &lam_, &h_, &h_trial_, &ds_, &dl_, &s_trial_, &active_, &initialized_, &dv_, &w_, &c_}) v->resize(n);
  wd_.resize(n); wc_.resize(n);
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const NlpStageStructure& s = problem.structure(k);
    const int nxq1 = k < N_ ? problem.structure(k + 1).nxq : 0, ndx1 = k < N_ ? problem.structure(k + 1).ndx : 0;
    evals_[ks].allocate(s, nxq1, ndx1);
    evals_trial_[ks].allocate(s, nxq1, ndx1);
    xs_trial_[ks] = VectorXd::Zero(s.nxq);
    us_trial_[ks] = VectorXd::Zero(s.nu);
    defect_[ks] = VectorXd::Zero(ndx1);
    tangent_[ks] = VectorXd::Zero(s.ndx);
    jac_[ks] = MatrixXd::Zero(ndx1, ndx1);
    const int rows = static_cast<int>(s.idxbu.size() + s.idxbx.size()) + s.ng;
    for (auto* v : {&s_, &lam_, &h_, &h_trial_, &ds_, &dl_, &s_trial_, &active_, &initialized_})
      (*v)[ks] = VectorXd::Zero(2 * rows);
    dv_[ks] = VectorXd::Zero(rows);
    w_[ks] = VectorXd::Zero(s.ng);
    c_[ks] = VectorXd::Zero(s.ng);
    wd_[ks] = MatrixXd::Zero(s.ng, s.nu);
    wc_[ks] = MatrixXd::Zero(s.ng, s.ndx);
    for (OcpQp* q : {&qp_, &cqp_}) {
      q->stage(k).idxbu = s.idxbu;
      q->stage(k).idxbx = s.idxbx;
    }
  }
}

void NlpIpmSolver::resetDuals() { fresh_ = true; }

void NlpIpmSolver::shiftDuals() {
  for (int k = 0; k < N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    if (s_[ks].size() == s_[ks + 1].size()) {
      s_[ks] = s_[ks + 1];
      lam_[ks] = lam_[ks + 1];
      initialized_[ks] = initialized_[ks + 1];
    } else {
      initialized_[ks].setZero();
    }
  }
}

bool NlpIpmSolver::evaluateAll(const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us, bool derivatives,
                               std::vector<StageEvaluation>& evals) {
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    StageEvaluation& e = evals[ks];
    problem_.evaluate(k, xs[ks], k < N_ ? us[ks] : us_trial_[static_cast<std::size_t>(N_)], derivatives, e);
    if (!std::isfinite(e.cost) || !e.f.allFinite() || !e.g.allFinite() || !e.xb.allFinite()) return false;
    if (derivatives && !(e.Fx.allFinite() && e.Fu.allFinite() && e.gx.allFinite() && e.gu.allFinite() &&
                         e.Hxx.allFinite() && e.Huu.allFinite() && e.Hux.allFinite() && e.Gx.allFinite() &&
                         e.Gu.allFinite()))
      return false;
  }
  return true;
}

// Same linearization as SqpSolver::linearize (multiple shooting on manifolds, MATHEMATICS.md §4).
void NlpIpmSolver::linearize(const VectorXd& x_init, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us,
                             double regularization) {
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const StageEvaluation& e = evals_[ks];
    StageQp& s = qp_.stage(k);
    if (k < N_) {
      problem_.difference(k + 1, xs[ks + 1], e.f, defect_[ks]);
      problem_.differenceJacobian(k + 1, xs[ks + 1], e.f, jac_[ks]);
      s.b = defect_[ks];
      if (jac_[ks].isIdentity(0.0)) {
        s.A = e.Fx;
        s.B = e.Fu;
      } else {
        s.A.noalias() = jac_[ks] * e.Fx;
        s.B.noalias() = jac_[ks] * e.Fu;
      }
    }
    s.Q = e.Hxx;
    s.Q.diagonal().array() += regularization;
    s.R = e.Huu;
    s.R.diagonal().array() += regularization;
    s.S = e.Hux;
    s.q = e.gx;
    s.r = e.gu;
    for (std::size_t i = 0; i < s.idxbu.size(); ++i) {
      const auto ii = static_cast<Eigen::Index>(i);
      const double v = us[ks](s.idxbu[i]);
      s.lbu(ii) = e.lbu(ii) - v;
      s.ubu(ii) = e.ubu(ii) - v;
    }
    s.lbx = e.lbx - e.xb;
    s.ubx = e.ubx - e.xb;
    s.C = e.Gx;
    s.D = e.Gu;
    s.lg = e.lg - e.g;
    s.ug = e.ug - e.g;
    s.mask_lbu = e.mask_lbu; s.mask_ubu = e.mask_ubu;
    s.mask_lbx = e.mask_lbx; s.mask_ubx = e.mask_ubx;
    s.mask_lg = e.mask_lg; s.mask_ug = e.mask_ug;
  }
  problem_.difference(0, xs[0], x_init, qp_.x0());
}

void NlpIpmSolver::computeSides(const std::vector<VectorXd>& us, const std::vector<StageEvaluation>& evals,
                                std::vector<VectorXd>& h, bool update_active) {
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const NlpStageStructure& st = problem_.structure(k);
    const VectorXd& u = k < N_ ? us[ks] : us_trial_[static_cast<std::size_t>(N_)];
    const int rows = static_cast<int>(dv_[ks].size());
    for (int r = 0; r < rows; ++r) {
      const RowValue rv = rowValue(st, evals[ks], u, r);
      h[ks](2 * r) = rv.v - rv.lb;
      h[ks](2 * r + 1) = rv.ub - rv.v;
      if (update_active) {  // the active set is defined at the linearization point (masks do not depend on x)
        active_[ks](2 * r) = rv.mlb != 0.0 && !rv.equality() ? 1.0 : 0.0;
        active_[ks](2 * r + 1) = rv.mub != 0.0 && !rv.equality() ? 1.0 : 0.0;
      }
    }
  }
}

void NlpIpmSolver::condense(double mu) {
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const StageQp& q = qp_.stage(k);
    StageQp& c = cqp_.stage(k);
    c = q;  // same sizes: storage reused
    const StageDims& d = dims_[ks];
    const VectorXd& s = s_[ks];
    const VectorXd& l = lam_[ks];
    const VectorXd& h = h_[ks];
    const VectorXd& a = active_[ks];
    w_[ks].setZero();
    c_[ks].setZero();
    bool any_general = false;
    for (int r = 0; r < d.nbu + d.nbx + d.ng; ++r) {
      for (int side = 0; side < 2; ++side) {
        const int i = 2 * r + side;
        if (a(i) == 0.0) continue;
        const double sigma_weight = l(i) / s(i);                    // lambda / s
        const double coef = (l(i) * h(i) - mu) / s(i) - l(i);       // gradient coefficient of h_i
        const double sgn = side == 0 ? 1.0 : -1.0;                  // dh/dv
        if (r < d.nbu) {
          const int j = q.idxbu[static_cast<std::size_t>(r)];
          c.R(j, j) += sigma_weight;
          c.r(j) += sgn * coef;
        } else if (r < d.nbu + d.nbx) {
          const int j = q.idxbx[static_cast<std::size_t>(r - d.nbu)];
          c.Q(j, j) += sigma_weight;
          c.q(j) += sgn * coef;
        } else {
          const int g = r - d.nbu - d.nbx;
          w_[ks](g) += sigma_weight;
          c_[ks](g) += sgn * coef;
          any_general = true;
        }
      }
      // Inequality sides leave the QP (condensed into the cost); equality rows stay (projected).
      if (r < d.nbu) {
        if (!(q.mask_lbu(r) != 0.0 && q.mask_ubu(r) != 0.0 && q.lbu(r) == q.ubu(r))) c.mask_lbu(r) = c.mask_ubu(r) = 0.0;
      } else if (r < d.nbu + d.nbx) {
        const int i = r - d.nbu;
        if (!(q.mask_lbx(i) != 0.0 && q.mask_ubx(i) != 0.0 && q.lbx(i) == q.ubx(i))) c.mask_lbx(i) = c.mask_ubx(i) = 0.0;
      } else {
        const int i = r - d.nbu - d.nbx;
        if (!(q.mask_lg(i) != 0.0 && q.mask_ug(i) != 0.0 && q.lg(i) == q.ug(i))) c.mask_lg(i) = c.mask_ug(i) = 0.0;
      }
    }
    if (any_general) {
      // H += G' diag(w) G for the general rows: R += D'WD, S += D'WC, Q += C'WC; gradient += G' c.
      wd_[ks].noalias() = w_[ks].asDiagonal() * q.D;
      wc_[ks].noalias() = w_[ks].asDiagonal() * q.C;
      if (d.nu > 0) {
        c.R.noalias() += q.D.transpose() * wd_[ks];
        c.S.noalias() += q.D.transpose() * wc_[ks];
        c.r.noalias() += q.D.transpose() * c_[ks];
      }
      c.Q.noalias() += q.C.transpose() * wc_[ks];
      c.q.noalias() += q.C.transpose() * c_[ks];
    }
  }
  cqp_.x0() = qp_.x0();
}

double NlpIpmSolver::merit(const VectorXd& x_init, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us,
                           const std::vector<StageEvaluation>& evals, const std::vector<VectorXd>& h,
                           const std::vector<VectorXd>& s, double mu, double penalty, double* violation, double* noise) {
  double cost = 0.0, barrier = 0.0, viol = 0.0, cost_scale = 0.0, viol_scale = 0.0;
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const StageEvaluation& e = evals[ks];
    cost += e.cost;
    cost_scale += std::abs(e.cost);
    if (k < N_) {
      problem_.difference(k + 1, xs[ks + 1], e.f, tangent_[ks + 1]);
      viol += tangent_[ks + 1].lpNorm<1>();
      viol_scale += e.f.lpNorm<1>() + xs[ks + 1].lpNorm<1>();
    }
    const NlpStageStructure& st = problem_.structure(k);
    const VectorXd& u = k < N_ ? us[ks] : us_trial_[static_cast<std::size_t>(N_)];
    const int rows = static_cast<int>(dv_[ks].size());
    for (int r = 0; r < rows; ++r) {
      const RowValue rv = rowValue(st, e, u, r);
      viol_scale += std::abs(rv.v);
      if (rv.equality()) viol += std::abs(rv.v - rv.lb);
      for (int side = 0; side < 2; ++side) {
        const int i = 2 * r + side;
        if (active_[ks](i) == 0.0) continue;
        barrier -= mu * std::log(s[ks](i));
        cost_scale += mu * std::abs(std::log(s[ks](i)));
        viol += std::abs(h[ks](i) - s[ks](i));
        viol_scale += std::abs(h[ks](i)) + s[ks](i);
      }
    }
  }
  problem_.difference(0, xs[0], x_init, tangent_[0]);
  viol += tangent_[0].lpNorm<1>();
  viol_scale += x_init.lpNorm<1>() + xs[0].lpNorm<1>();
  if (violation) *violation = viol;
  if (noise) *noise = cost_scale + penalty * viol_scale;
  return cost + barrier + penalty * viol;
}

NlpResiduals NlpIpmSolver::residuals() {
  // Identical to SqpSolver: KKT of the linearization at step 0 with the latest multipliers. Inequality
  // multipliers are the IPM duals (lower side -> lam_lb, upper side -> lam_ub); equality-row
  // multipliers and pi come from the last Newton step. Feasibility and complementarity therefore use
  // the row values at the iterate (h), not the slacks.
  res_sol_.setZero();
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    if (k < N_) res_sol_.pi[ks] = csol_.pi[ks];
    const StageDims& d = dims_[ks];
    const VectorXd& l = lam_[ks];
    const VectorXd& a = active_[ks];
    for (int r = 0; r < d.nbu + d.nbx + d.ng; ++r) {
      const bool ineq = a(2 * r) != 0.0 || a(2 * r + 1) != 0.0;
      double ll, lu;
      if (r < d.nbu) { ll = csol_.lam_lbu[ks](r); lu = csol_.lam_ubu[ks](r); }
      else if (r < d.nbu + d.nbx) { ll = csol_.lam_lbx[ks](r - d.nbu); lu = csol_.lam_ubx[ks](r - d.nbu); }
      else { ll = csol_.lam_lg[ks](r - d.nbu - d.nbx); lu = csol_.lam_ug[ks](r - d.nbu - d.nbx); }
      if (ineq) {
        ll = a(2 * r) != 0.0 ? l(2 * r) : 0.0;
        lu = a(2 * r + 1) != 0.0 ? l(2 * r + 1) : 0.0;
      }
      if (r < d.nbu) { res_sol_.lam_lbu[ks](r) = ll; res_sol_.lam_ubu[ks](r) = lu; }
      else if (r < d.nbu + d.nbx) { res_sol_.lam_lbx[ks](r - d.nbu) = ll; res_sol_.lam_ubx[ks](r - d.nbu) = lu; }
      else { res_sol_.lam_lg[ks](r - d.nbu - d.nbx) = ll; res_sol_.lam_ug[ks](r - d.nbu - d.nbx) = lu; }
    }
  }
  const KktResiduals q = checker_.compute(qp_, res_sol_, 0.0);
  NlpResiduals r;
  r.stationarity = q.stationarity;
  r.defect = q.dynamics;
  r.initial_state = q.initial_state;
  r.equality = q.equality;
  r.primal = q.primal;
  r.dual = q.dual;
  r.complementarity = q.complementarity;
  r.finite = q.finite;
  for (const auto& e : evals_) r.cost += e.cost;
  return r;
}

IpmResult NlpIpmSolver::solve(const VectorXd& x_init, std::vector<VectorXd>& xs, std::vector<VectorXd>& us,
                              const IpmSettings& st) {
  const auto t_total = Clock::now();
  IpmResult result;
  IpmTimings& tm = result.timings;
  for (int k = 0; k <= N_; ++k)
    if (!problem_.structure(k).idxs.empty()) {
      result.status = IpmStatus::Unsupported;
      return result;
    }
  bool valid = static_cast<int>(xs.size()) == N_ + 1 && static_cast<int>(us.size()) == N_ && st.max_iterations >= 1 &&
               st.max_iterations <= max_iterations_cap_ && x_init.size() == problem_.structure(0).nxq && x_init.allFinite();
  for (int k = 0; valid && k <= N_; ++k) {
    valid = xs[static_cast<std::size_t>(k)].size() == problem_.structure(k).nxq && xs[static_cast<std::size_t>(k)].allFinite();
    if (valid && k < N_) valid = us[static_cast<std::size_t>(k)].size() == problem_.structure(k).nu && us[static_cast<std::size_t>(k)].allFinite();
  }
  if (!valid) return result;
  if (fresh_) {
    for (auto& v : initialized_) v.setZero();
    for (auto& v : lam_) v.setZero();
    csol_.setZero();
    mu_ = st.mu_initial;
    fresh_ = false;
  } else if (st.reset_barrier) {
    mu_ = st.mu_initial;
  }

  auto t = Clock::now();
  if (!evaluateAll(xs, us, true, evals_)) {
    result.status = IpmStatus::EvaluationFailure;
    return result;
  }
  tm.evaluate_derivatives += usSince(t);
  ++tm.evaluations_derivatives;
  t = Clock::now();
  linearize(x_init, xs, us, st.regularization);
  computeSides(us, evals_, h_, true);
  for (int k = 0; k <= N_; ++k) {  // initialize newly active sides (IPOPT/OCS2 rule)
    const auto ks = static_cast<std::size_t>(k);
    for (Eigen::Index i = 0; i < h_[ks].size(); ++i) {
      if (active_[ks](i) == 0.0) {  // inactive now: a later reactivation must not inherit stale s, lambda
        initialized_[ks](i) = 0.0;
        continue;
      }
      if (initialized_[ks](i) != 0.0) continue;
      s_[ks](i) = (1.0 + st.init_margin) * std::max(h_[ks](i), st.slack_floor);
      lam_[ks](i) = (1.0 + st.init_margin) * std::max(mu_ / s_[ks](i), st.dual_floor);
      initialized_[ks](i) = 1.0;
    }
  }
  tm.linearize += usSince(t);
  double penalty = st.penalty_min;
  t = Clock::now();
  NlpResiduals res = residuals();
  tm.residuals += usSince(t);

  double longest_iteration_us = 0.0;
  for (int it = 0; it < st.max_iterations; ++it) {
    const auto t_iteration = Clock::now();
    // ---- adaptive budget: never start an iteration that is predicted to overrun the time budget ------
    if (it >= st.min_iterations && st.time_budget_us > 0.0 &&
        usSince(t_total) + longest_iteration_us > st.time_budget_us) {
      result.stop = StopReason::TimeBudget;
      break;
    }
    // ---- barrier update (monotone): E_mu <= kappa_eps * mu ------------------------------------------
    double gap = 0.0, comp = 0.0;
    for (int k = 0; k <= N_; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      for (Eigen::Index i = 0; i < h_[ks].size(); ++i) {
        if (active_[ks](i) == 0.0) continue;
        gap = std::max(gap, std::abs(h_[ks](i) - s_[ks](i)));
        comp = std::max(comp, std::abs(s_[ks](i) * lam_[ks](i) - mu_));
      }
    }
    const double e_mu = std::max({res.stationarity, res.defect, res.initial_state, res.equality, gap, comp});
    if (mu_ > st.mu_target && e_mu <= st.barrier_tol_factor * mu_)
      mu_ = std::max(st.mu_target, std::min(st.mu_linear * mu_, std::pow(mu_, st.mu_superlinear)));

    // ---- Newton step: condensed LQ problem (equalities projected), one Riccati ---------------------------
    t = Clock::now();
    condense(mu_);
    tm.condense += usSince(t);
    const qp::QpSolveInfo qi = backend_.solve(cqp_, csol_, st.qp);
    tm.qp_project += qi.project_us + qi.recreate_us;
    tm.qp_pack += qi.pack_us;
    tm.qp_solve += qi.solve_us;
    tm.qp_recover += qi.recover_us + qi.unpack_us;
    result.qp_iterations += qi.iterations;
    t = Clock::now();
    const KktResiduals step_kkt = step_checker_.compute(cqp_, csol_, 0.0);
    tm.qp_check += usSince(t);
    const bool step_ok = qi.status == qp::QpStatus::Success && step_kkt.finite &&
                         step_kkt.maxPrimal() <= st.step_primal_tol &&
                         step_kkt.stationarity <= st.step_stationarity_rtol * (1.0 + step_kkt.stationarity_scale);
    if (!step_ok) {
      result.status = IpmStatus::StepFailure;
      result.iterations = it;
      break;
    }

    // ---- slack and dual directions, fraction to boundary --------------------------------------------
    t = Clock::now();
    double alpha_s = 1.0, alpha_l = 1.0, D = 0.0, mult = 0.0;
    for (int k = 0; k <= N_; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      const StageQp& q = qp_.stage(k);
      const StageDims& d = dims_[ks];
      const VectorXd& dx = csol_.x[ks];
      const VectorXd& du = csol_.u[ks];
      D += q.q.dot(dx) + (d.nu > 0 ? q.r.dot(du) : 0.0);
      VectorXd& dv = dv_[ks];
      for (int r = 0; r < d.nbu; ++r) dv(r) = du(q.idxbu[static_cast<std::size_t>(r)]);
      for (int r = 0; r < d.nbx; ++r) dv(d.nbu + r) = dx(q.idxbx[static_cast<std::size_t>(r)]);
      if (d.ng > 0) {
        dv.segment(d.nbu + d.nbx, d.ng).noalias() = q.C * dx;
        if (d.nu > 0) dv.segment(d.nbu + d.nbx, d.ng).noalias() += q.D * du;
      }
      for (int r = 0; r < d.nbu + d.nbx + d.ng; ++r) {
        for (int side = 0; side < 2; ++side) {
          const int i = 2 * r + side;
          if (active_[ks](i) == 0.0) { ds_[ks](i) = dl_[ks](i) = 0.0; continue; }
          const double s = s_[ks](i), l = lam_[ks](i);
          const double dsi = h_[ks](i) + (side == 0 ? dv(r) : -dv(r)) - s;
          const double dli = (mu_ - l * (s + dsi)) / s;
          ds_[ks](i) = dsi;
          dl_[ks](i) = dli;
          if (dsi < 0.0) alpha_s = std::min(alpha_s, -st.fraction_to_boundary * s / dsi);
          if (dli < 0.0) alpha_l = std::min(alpha_l, -st.fraction_to_boundary * l / dli);
          D -= mu_ * dsi / s;
          mult = std::max(mult, std::abs(l + dli));
        }
      }
      if (k < N_) mult = std::max(mult, csol_.pi[ks].lpNorm<Eigen::Infinity>());
      for (int r = 0; r < d.ng; ++r) mult = std::max(mult, std::abs(csol_.lam_ug[ks](r) - csol_.lam_lg[ks](r)));
      for (int r = 0; r < d.nbu; ++r) mult = std::max(mult, std::abs(csol_.lam_ubu[ks](r) - csol_.lam_lbu[ks](r)));
    }
    tm.step += usSince(t);

    // ---- line search on the l1 barrier merit (MATHEMATICS.md §8) -----------------------------------------
    t = Clock::now();
    const double lam_pen = st.penalty_factor * mult;
    penalty = std::max({st.penalty_min, lam_pen, 0.5 * (penalty + lam_pen)});
    double viol0 = 0.0, noise0 = 0.0;
    const double phi0 = merit(x_init, xs, us, evals_, h_, s_, mu_, penalty, &viol0, &noise0);
    D -= penalty * viol0;
    double alpha = alpha_s;
    bool accepted = false;
    for (int b = 0; b <= st.max_backtracks; ++b) {
      for (int k = 0; k <= N_; ++k) {
        const auto ks = static_cast<std::size_t>(k);
        tangent_[ks].noalias() = alpha * csol_.x[ks];
        problem_.integrate(k, xs[ks], tangent_[ks], xs_trial_[ks]);
        if (k < N_) us_trial_[ks].noalias() = us[ks] + alpha * csol_.u[ks];
        s_trial_[ks] = s_[ks] + alpha * ds_[ks];
      }
      const auto t_eval = Clock::now();
      const bool ok = evaluateAll(xs_trial_, us_trial_, false, evals_trial_);
      const double eval_us = usSince(t_eval);
      tm.evaluate_values += eval_us;
      tm.line_search -= eval_us;
      ++tm.evaluations_values;
      if (ok) {
        computeSides(us_trial_, evals_trial_, h_trial_, false);
        double noise1 = 0.0;
        const double phi = merit(x_init, xs_trial_, us_trial_, evals_trial_, h_trial_, s_trial_, mu_, penalty, nullptr, &noise1);
        const double noise = 1e2 * std::numeric_limits<double>::epsilon() * (std::max(noise0, noise1) + 1.0);
        if (!st.line_search || phi <= phi0 + st.armijo * alpha * D + noise) {
          accepted = true;
          break;
        }
      } else if (!st.line_search) {
        break;
      }
      if (!st.line_search) break;
      alpha *= st.backtrack;
    }
    tm.line_search += usSince(t);
    if (!accepted) {
      result.status = IpmStatus::LineSearchFailure;
      result.iterations = it;
      break;
    }
    result.min_alpha = std::min(result.min_alpha, alpha);
    result.min_alpha_boundary = std::min(result.min_alpha_boundary, alpha_s);
    const double alpha_dual = std::min(alpha, alpha_l);
    for (int k = 0; k <= N_; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      xs[ks].swap(xs_trial_[ks]);
      if (k < N_) us[ks].swap(us_trial_[ks]);
      s_[ks].swap(s_trial_[ks]);
      lam_[ks] += alpha_dual * dl_[ks];
    }

    // ---- new iterate: linearize, NLP residuals (identical to the SQP) ---------------------------------
    t = Clock::now();
    if (!evaluateAll(xs, us, true, evals_)) {
      result.status = IpmStatus::EvaluationFailure;
      result.iterations = it + 1;
      break;
    }
    tm.evaluate_derivatives += usSince(t);
    ++tm.evaluations_derivatives;
    t = Clock::now();
    linearize(x_init, xs, us, st.regularization);
    computeSides(us, evals_, h_, true);
    tm.linearize += usSince(t);
    t = Clock::now();
    res = residuals();
    tm.residuals += usSince(t);
    result.iterations = it + 1;
    result.residuals = res;
    longest_iteration_us = std::max(longest_iteration_us, usSince(t_iteration));
    if (res.finite && res.stationarity <= st.tol_stationarity && res.maxPrimal() <= st.tol_primal &&
        res.dual <= st.tol_dual && res.complementarity <= st.tol_complementarity) {
      result.status = IpmStatus::Converged;
      result.stop = StopReason::Converged;
      break;
    }
    result.status = IpmStatus::IterationLimit;
    result.stop = StopReason::IterationCap;
    if (it + 1 >= st.min_iterations && res.maxPrimal() <= st.rti_primal_threshold &&
        res.stationarity <= st.rti_stationarity_threshold) {
      result.stop = StopReason::Residual;  // good enough for this tick: save the budget
      break;
    }
  }
  result.mu = mu_;
  result.min_slack = std::numeric_limits<double>::infinity();
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    for (Eigen::Index i = 0; i < h_[ks].size(); ++i) {
      if (active_[ks](i) == 0.0) continue;
      result.max_violation = std::max(result.max_violation, -h_[ks](i));
      result.max_slack_gap = std::max(result.max_slack_gap, std::abs(h_[ks](i) - s_[ks](i)));
      result.min_slack = std::min(result.min_slack, s_[ks](i));
    }
  }
  result.time_total_us = usSince(t_total);
  return result;
}

}  // namespace hc::ocp
