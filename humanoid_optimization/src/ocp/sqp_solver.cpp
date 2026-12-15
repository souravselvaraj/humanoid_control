#include "humanoid_optimization/ocp/sqp_solver.hpp"

#include "humanoid_optimization/qp/scaled_backend.hpp"

#include "humanoid_common/worker_pool.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hc::ocp {

namespace {

using Clock = std::chrono::steady_clock;
double usSince(Clock::time_point t0) { return std::chrono::duration<double, std::micro>(Clock::now() - t0).count(); }

std::vector<StageDims> makeDims(const NonlinearOcp& p) {
  const int N = p.horizon();
  if (N < 1) throw std::invalid_argument("SqpSolver: horizon must be >= 1");
  std::vector<StageDims> dims(static_cast<std::size_t>(N + 1));
  for (int k = 0; k <= N; ++k) {
    const NlpStageStructure& s = p.structure(k);
    if (k == 0 && !s.idxbx.empty()) throw std::invalid_argument("SqpSolver: no state boxes at stage 0 (x0 is fixed)");
    if (k == N && s.nu != 0) throw std::invalid_argument("SqpSolver: terminal stage must have nu == 0");
    dims[static_cast<std::size_t>(k)] = {s.ndx, s.nu, static_cast<int>(s.idxbu.size()), static_cast<int>(s.idxbx.size()),
                                         s.ng, static_cast<int>(s.idxs.size())};
  }
  return dims;
}

std::unique_ptr<qp::OcpQpBackend> makeBackend(const std::vector<StageDims>& dims, qp::HpipmMode mode, int cap,
                                              const QpBackendOptions& o) {
  std::unique_ptr<qp::OcpQpBackend> inner;
  if (o.strategy == QpStrategy::Full) inner = std::make_unique<qp::HpipmOcpSolver>(dims, mode, cap);
  else inner = std::make_unique<qp::ProjectedHpipmSolver>(dims, mode, cap, o.projection);
  if (!o.scaling) return inner;
  return std::make_unique<qp::ScaledBackend>(dims, std::move(inner), o.scaling_settings);
}

int softIndex(const std::vector<int>& idxs, int row) {
  for (std::size_t j = 0; j < idxs.size(); ++j)
    if (idxs[j] == row) return static_cast<int>(j);
  return -1;
}

}  // namespace

const char* toString(StopReason reason) {
  switch (reason) {
    case StopReason::Converged: return "Converged";
    case StopReason::Residual: return "Residual";
    case StopReason::TimeBudget: return "TimeBudget";
    case StopReason::IterationCap: return "IterationCap";
    case StopReason::Failure: return "Failure";
  }
  return "Unknown";
}

const char* toString(SqpStatus status) {
  switch (status) {
    case SqpStatus::Converged: return "Converged";
    case SqpStatus::IterationLimit: return "IterationLimit";
    case SqpStatus::QpFailure: return "QpFailure";
    case SqpStatus::LineSearchFailure: return "LineSearchFailure";
    case SqpStatus::EvaluationFailure: return "EvaluationFailure";
    case SqpStatus::InvalidInput: return "InvalidInput";
  }
  return "Unknown";
}

double NlpResiduals::maxPrimal() const { return std::max({defect, initial_state, equality, primal}); }

void StageEvaluation::allocate(const NlpStageStructure& s, int nxq_next, int ndx_next) {
  const int nbu = static_cast<int>(s.idxbu.size()), nbx = static_cast<int>(s.idxbx.size());
  f = VectorXd::Zero(nxq_next);
  Fx = MatrixXd::Zero(ndx_next, s.ndx);
  Fu = MatrixXd::Zero(ndx_next, s.nu);
  gx = VectorXd::Zero(s.ndx);
  gu = VectorXd::Zero(s.nu);
  Hxx = MatrixXd::Zero(s.ndx, s.ndx);
  Huu = MatrixXd::Zero(s.nu, s.nu);
  Hux = MatrixXd::Zero(s.nu, s.ndx);
  xb = VectorXd::Zero(nbx); lbx = VectorXd::Zero(nbx); ubx = VectorXd::Zero(nbx);
  lbu = VectorXd::Zero(nbu); ubu = VectorXd::Zero(nbu);
  g = VectorXd::Zero(s.ng); lg = VectorXd::Zero(s.ng); ug = VectorXd::Zero(s.ng);
  Gx = MatrixXd::Zero(s.ng, s.ndx);
  Gu = MatrixXd::Zero(s.ng, s.nu);
  mask_lbu = VectorXd::Ones(nbu); mask_ubu = VectorXd::Ones(nbu);
  mask_lbx = VectorXd::Ones(nbx); mask_ubx = VectorXd::Ones(nbx);
  mask_lg = VectorXd::Ones(s.ng); mask_ug = VectorXd::Ones(s.ng);
}

SqpSolver::SqpSolver(const NonlinearOcp& problem, qp::HpipmMode mode, int max_iterations_cap, int qp_iteration_cap,
                     QpBackendOptions qp_options)
    : problem_(problem),
      N_(problem.horizon()),
      max_iterations_cap_(max_iterations_cap),
      dims_(makeDims(problem)),
      qp_(dims_),
      qp_sol_(dims_),
      zero_step_(dims_),
      qp_solver_(makeBackend(dims_, mode, qp_iteration_cap, qp_options)),
      checker_(dims_) {
  const auto n = static_cast<std::size_t>(N_ + 1);
  evals_.resize(n);
  evals_trial_.resize(n);
  xs_trial_.resize(n);
  us_trial_.resize(n);
  tangent_.resize(n);
  defect_.resize(n);
  jac_.resize(n);
  stage_ok_.assign(n, 1);
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const NlpStageStructure& s = problem.structure(k);
    const int nxq_next = k < N_ ? problem.structure(k + 1).nxq : 0;
    const int ndx_next = k < N_ ? problem.structure(k + 1).ndx : 0;
    evals_[ks].allocate(s, nxq_next, ndx_next);
    evals_trial_[ks].allocate(s, nxq_next, ndx_next);
    xs_trial_[ks] = VectorXd::Zero(s.nxq);
    us_trial_[ks] = VectorXd::Zero(s.nu);
    tangent_[ks] = VectorXd::Zero(s.ndx);
    defect_[ks] = VectorXd::Zero(ndx_next);
    jac_[ks] = MatrixXd::Zero(ndx_next, ndx_next);
    // Constant structure of the QP: box indices and soft rows.
    StageQp& q = qp_.stage(k);
    q.idxbu = s.idxbu;
    q.idxbx = s.idxbx;
    q.idxs = s.idxs;
    q.Zl = s.Zl; q.Zu = s.Zu; q.zl = s.zl; q.zu = s.zu;
  }
  log_.reserve(static_cast<std::size_t>(max_iterations_cap));
}

void SqpSolver::setWorkerPool(common::WorkerPool* pool) {
  pool_ = problem_.parallelStages() ? pool : nullptr;
  checker_.setWorkerPool(pool);
  qp_solver_->setWorkerPool(pool);
}

void SqpSolver::shiftQpGuess(int n) {
  if (n <= 0 || !have_guess_) return;
  auto shift = [&](std::vector<VectorXd>& v) {
    const int last = static_cast<int>(v.size()) - 1;
    for (int k = 0; k <= last; ++k) {
      const auto to = static_cast<std::size_t>(k), from = static_cast<std::size_t>(std::min(k + n, last));
      if (from != to && v[from].size() == v[to].size()) v[to] = v[from];  // other size (terminal stage): the stage keeps its own
    }
  };
  for (auto* v : {&qp_sol_.pi, &qp_sol_.lam_lbu, &qp_sol_.lam_ubu, &qp_sol_.lam_lbx, &qp_sol_.lam_ubx, &qp_sol_.lam_lg, &qp_sol_.lam_ug,
                  &qp_sol_.sl, &qp_sol_.su, &qp_sol_.lam_ls, &qp_sol_.lam_us})
    shift(*v);
  guess_shifted_ = true;
}

bool SqpSolver::evaluateAll(const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us, bool derivatives,
                            std::vector<StageEvaluation>& evals) {
  // Every stage is evaluated (also after a non-finite one: on failure the evaluations are not used).
  auto body = [&](int k) {
    const auto ks = static_cast<std::size_t>(k);
    StageEvaluation& e = evals[ks];
    problem_.evaluate(k, xs[ks], k < N_ ? us[ks] : us_trial_[static_cast<std::size_t>(N_)], derivatives, e);
    bool ok = std::isfinite(e.cost) && e.f.allFinite() && e.g.allFinite() && e.xb.allFinite();
    if (ok && derivatives)
      ok = e.Fx.allFinite() && e.Fu.allFinite() && e.gx.allFinite() && e.gu.allFinite() && e.Hxx.allFinite() && e.Huu.allFinite() &&
           e.Hux.allFinite() && e.Gx.allFinite() && e.Gu.allFinite();
    stage_ok_[ks] = ok ? 1 : 0;
  };
  if (pool_ != nullptr) pool_->run(N_ + 1, body);
  else
    for (int k = 0; k <= N_; ++k) body(k);
  for (int k = 0; k <= N_; ++k)
    if (!stage_ok_[static_cast<std::size_t>(k)]) return false;
  return true;
}

void SqpSolver::linearize(const VectorXd& x_init, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us,
                          double regularization) {
  // Stage k writes qp stage k, defect_[k], jac_[k] and (differenceJacobian(k + 1)) the problem's stage k+1 scratch.
  auto body = [&](int k) {
    const auto ks = static_cast<std::size_t>(k);
    const StageEvaluation& e = evals_[ks];
    StageQp& s = qp_.stage(k);
    if (k < N_) {
      // Defect d = F(x_k, u_k) (-) x_{k+1}; A = J_d Fx, B = J_d Fu (MATHEMATICS.md §4).
      problem_.difference(k + 1, xs[ks + 1], e.f, defect_[ks]);
      problem_.differenceJacobian(k + 1, xs[ks + 1], e.f, jac_[ks]);
      s.b = defect_[ks];
      if (jac_[ks].isIdentity(0.0)) {  // Euclidean state: J_d = I exactly; skip two GEMMs (O(n^2) check)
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
  };
  if (pool_ != nullptr) pool_->run(N_ + 1, body);
  else
    for (int k = 0; k <= N_; ++k) body(k);
  problem_.difference(0, xs[0], x_init, qp_.x0());  // fixed initial step: delta x_0 = x_init (-) x_0
}

double SqpSolver::merit(const VectorXd& x_init, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us,
                        const std::vector<StageEvaluation>& evals, double penalty, double* hard_violation,
                        double* soft_cost, double* noise) {
  // `noise`: magnitude of the quantities summed into phi, so that eps * noise bounds its rounding
  // error: |cost terms| + mu * (|F|_1 + |x_next|_1 + |constraint values|_1 + ...).
  double cost = 0.0, hard = 0.0, soft = 0.0, cost_scale = 0.0, hard_scale = 0.0;
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const StageEvaluation& e = evals[ks];
    const NlpStageStructure& st = problem_.structure(k);
    cost += e.cost;
    cost_scale += std::abs(e.cost);
    if (k < N_) {
      problem_.difference(k + 1, xs[ks + 1], e.f, tangent_[ks + 1]);
      hard += tangent_[ks + 1].lpNorm<1>();
      hard_scale += e.f.lpNorm<1>() + xs[ks + 1].lpNorm<1>();
    }
    const int nbu = static_cast<int>(st.idxbu.size()), nbx = static_cast<int>(st.idxbx.size());
    for (int row = 0; row < nbu + nbx + st.ng; ++row) {
      double v, lb, ub, mlb, mub;
      if (row < nbu) { v = us[ks](st.idxbu[static_cast<std::size_t>(row)]); lb = e.lbu(row); ub = e.ubu(row); mlb = e.mask_lbu(row); mub = e.mask_ubu(row); }
      else if (row < nbu + nbx) { const int i = row - nbu; v = e.xb(i); lb = e.lbx(i); ub = e.ubx(i); mlb = e.mask_lbx(i); mub = e.mask_ubx(i); }
      else { const int i = row - nbu - nbx; v = e.g(i); lb = e.lg(i); ub = e.ug(i); mlb = e.mask_lg(i); mub = e.mask_ug(i); }
      hard_scale += std::abs(v);
      const double vl = mlb != 0.0 ? std::max(0.0, lb - v) : 0.0;
      const double vu = mub != 0.0 ? std::max(0.0, v - ub) : 0.0;
      const int j = softIndex(st.idxs, row);
      if (j >= 0) {
        soft += st.zl(j) * vl + 0.5 * st.Zl(j) * vl * vl + st.zu(j) * vu + 0.5 * st.Zu(j) * vu * vu;
      } else if (mlb != 0.0 && mub != 0.0 && lb == ub) {
        hard += std::abs(v - lb);  // equality row
      } else {
        hard += vl + vu;
      }
    }
  }
  problem_.difference(0, xs[0], x_init, tangent_[0]);
  hard += tangent_[0].lpNorm<1>();
  hard_scale += x_init.lpNorm<1>() + xs[0].lpNorm<1>();
  if (hard_violation) *hard_violation = hard;
  if (soft_cost) *soft_cost = soft;
  if (noise) *noise = cost_scale + soft + penalty * hard_scale;
  return cost + soft + penalty * hard;
}

double SqpSolver::multiplierNorm() const {
  double m = 0.0;
  for (const auto& p : qp_sol_.pi) m = std::max(m, p.size() ? p.lpNorm<Eigen::Infinity>() : 0.0);
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const StageQp& s = qp_.stage(k);
    const StageDims& d = dims_[ks];
    auto side = [&](double lam, double mask) { return mask != 0.0 ? std::abs(lam) : 0.0; };
    for (int i = 0; i < d.nbu; ++i) {
      if (softIndex(s.idxs, i) >= 0) continue;
      m = std::max({m, side(qp_sol_.lam_lbu[ks](i), s.mask_lbu(i)), side(qp_sol_.lam_ubu[ks](i), s.mask_ubu(i)),
                    std::abs(qp_sol_.lam_ubu[ks](i) - qp_sol_.lam_lbu[ks](i)) * s.mask_lbu(i) * s.mask_ubu(i)});
    }
    for (int i = 0; i < d.nbx; ++i) {
      if (softIndex(s.idxs, d.nbu + i) >= 0) continue;
      m = std::max({m, side(qp_sol_.lam_lbx[ks](i), s.mask_lbx(i)), side(qp_sol_.lam_ubx[ks](i), s.mask_ubx(i))});
    }
    for (int i = 0; i < d.ng; ++i) {
      if (softIndex(s.idxs, d.nbu + d.nbx + i) >= 0) continue;
      const bool eq = s.mask_lg(i) != 0.0 && s.mask_ug(i) != 0.0 && s.lg(i) == s.ug(i);
      // Equality rows: only the net multiplier is meaningful (the split between sides is not).
      m = std::max(m, eq ? std::abs(qp_sol_.lam_ug[ks](i) - qp_sol_.lam_lg[ks](i))
                         : std::max(side(qp_sol_.lam_lg[ks](i), s.mask_lg(i)), side(qp_sol_.lam_ug[ks](i), s.mask_ug(i))));
    }
  }
  return m;
}

NlpResiduals SqpSolver::nlpResiduals(double equality_tol) {
  // QP KKT residuals of the linearization at the current iterate, evaluated at step 0 with the
  // latest multipliers. Soft slacks are the current violations of the soft rows.
  zero_step_.setZero();
  for (std::size_t k = 0; k < zero_step_.pi.size(); ++k) zero_step_.pi[k] = qp_sol_.pi[k];
  NlpResiduals r;
  for (int k = 0; k <= N_; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    zero_step_.lam_lbu[ks] = qp_sol_.lam_lbu[ks]; zero_step_.lam_ubu[ks] = qp_sol_.lam_ubu[ks];
    zero_step_.lam_lbx[ks] = qp_sol_.lam_lbx[ks]; zero_step_.lam_ubx[ks] = qp_sol_.lam_ubx[ks];
    zero_step_.lam_lg[ks] = qp_sol_.lam_lg[ks]; zero_step_.lam_ug[ks] = qp_sol_.lam_ug[ks];
    zero_step_.lam_ls[ks] = qp_sol_.lam_ls[ks]; zero_step_.lam_us[ks] = qp_sol_.lam_us[ks];
    const StageQp& s = qp_.stage(k);
    const StageDims& d = dims_[ks];
    for (int j = 0; j < d.ns; ++j) {
      const int row = s.idxs[static_cast<std::size_t>(j)];
      double lb, ub;  // delta bounds: row value at step 0 is 0
      if (row < d.nbu) { lb = s.lbu(row); ub = s.ubu(row); }
      else if (row < d.nbu + d.nbx) { lb = s.lbx(row - d.nbu); ub = s.ubx(row - d.nbu); }
      else { lb = s.lg(row - d.nbu - d.nbx); ub = s.ug(row - d.nbu - d.nbx); }
      double mlb, mub;
      if (row < d.nbu) { mlb = s.mask_lbu(row); mub = s.mask_ubu(row); }
      else if (row < d.nbu + d.nbx) { mlb = s.mask_lbx(row - d.nbu); mub = s.mask_ubx(row - d.nbu); }
      else { mlb = s.mask_lg(row - d.nbu - d.nbx); mub = s.mask_ug(row - d.nbu - d.nbx); }
      // An inactive (masked) side has no violation and hence no slack.
      zero_step_.sl[ks](j) = mlb != 0.0 ? std::max(0.0, lb) : 0.0;
      zero_step_.su[ks](j) = mub != 0.0 ? std::max(0.0, -ub) : 0.0;
      r.max_soft_slack = std::max({r.max_soft_slack, zero_step_.sl[ks](j), zero_step_.su[ks](j)});
    }
  }
  const KktResiduals q = checker_.compute(qp_, zero_step_, equality_tol);
  r.stationarity = q.stationarity;
  r.defect = q.dynamics;
  r.initial_state = q.initial_state;
  r.equality = q.equality;
  r.primal = q.primal;
  r.dual = q.dual;
  r.complementarity = q.complementarity;
  r.finite = q.finite;
  return r;
}

SqpResult SqpSolver::solve(const VectorXd& x_init, std::vector<VectorXd>& xs, std::vector<VectorXd>& us,
                           const SqpSettings& settings) {
  const auto t_total = Clock::now();
  SqpResult result;
  log_.clear();

  // ---- input validation ----------------------------------------------------------------------
  bool valid = static_cast<int>(xs.size()) == N_ + 1 && static_cast<int>(us.size()) == N_ &&
               settings.max_iterations >= 1 && settings.max_iterations <= max_iterations_cap_ &&
               x_init.size() == problem_.structure(0).nxq && x_init.allFinite();
  for (int k = 0; valid && k <= N_; ++k) {
    const NlpStageStructure& s = problem_.structure(k);
    valid = xs[static_cast<std::size_t>(k)].size() == s.nxq && xs[static_cast<std::size_t>(k)].allFinite();
    if (valid && k < N_) valid = us[static_cast<std::size_t>(k)].size() == s.nu && us[static_cast<std::size_t>(k)].allFinite();
  }
  if (!valid) {
    result.status = SqpStatus::InvalidInput;
    return result;
  }

  double penalty = settings.penalty_min;
  constexpr double kEqualityTol = 0.0;  // rows with lb == ub (exactly) are equalities

  SqpTimings& tm = result.timings;
  auto t = Clock::now();
  const bool evaluated = evaluateAll(xs, us, true, evals_);
  tm.evaluate_derivatives += usSince(t);
  ++tm.evaluations_derivatives;
  if (!evaluated) {
    result.status = SqpStatus::EvaluationFailure;
    return result;
  }
  t = Clock::now();
  linearize(x_init, xs, us, settings.regularization);
  tm.linearize += usSince(t);

  double longest_iteration_us = 0.0;
  for (int it = 0; it < settings.max_iterations; ++it) {
    const auto t_iteration = Clock::now();
    if (it >= settings.min_iterations && settings.time_budget_us > 0.0 &&
        usSince(t_total) + longest_iteration_us > settings.time_budget_us) {
      result.status = SqpStatus::IterationLimit;
      result.stop = StopReason::TimeBudget;
      result.time_total_us = usSince(t_total);
      return result;
    }
    SqpIterationInfo info;

    // ---- QP subproblem: HPIPM status AND independent KKT check ----------------------------------
    auto solveQp = [&](const qp::HpipmSettings& qs) {
      info.qp = qp_solver_->solve(qp_, qp_sol_, qs);
      tm.qp_pack += info.qp.pack_us;
      tm.qp_solve += info.qp.solve_us;
      tm.qp_unpack += info.qp.unpack_us;
      tm.qp_project += info.qp.project_us;
      tm.qp_recreate += info.qp.recreate_us;
      tm.qp_recover += info.qp.recover_us;
      tm.qp_scale += info.qp.scale_us;
      if (on_qp) on_qp(qp_, qp_sol_, info.qp, it);
      t = Clock::now();
      info.qp_kkt = checker_.compute(qp_, qp_sol_, kEqualityTol);
      tm.qp_check += usSince(t);
      result.qp_iterations += info.qp.iterations;
      return info.qp.status == qp::QpStatus::Success && satisfies(info.qp_kkt, settings.qp_acceptance);
    };
    info.warm = settings.qp_warm_start && have_guess_;
    bool qp_ok = false;
    if (info.warm) {
      qp::HpipmSettings ws = settings.qp;
      ws.warm_start = qp::WarmStart::CentralPath;
      ws.warm_mu = guess_shifted_ ? settings.warm_mu_shifted : settings.warm_mu_next;
      for (VectorXd& x : qp_sol_.x) x.setZero();  // the QP's variables are steps from the current iterate
      for (VectorXd& u : qp_sol_.u) u.setZero();
      qp_ok = solveQp(ws);
      if (!qp_ok) {
        info.cold_retry = true;
        ++result.cold_retries;
      }
    }
    if (!qp_ok) qp_ok = solveQp(settings.qp);
    have_guess_ = qp_ok;
    guess_shifted_ = false;
    if (!qp_ok) {
      log_.push_back(info);
      result.status = SqpStatus::QpFailure;
      result.iterations = it;
      result.time_total_us = usSince(t_total);
      return result;
    }

    // ---- step acceptance (l1 merit, Armijo backtracking) ---------------------------------------
    t = Clock::now();
    double alpha = 1.0;
    bool accepted = false;
    if (!settings.line_search) {
      // Full step (D-021): the step is taken whatever the merit, so neither the merit (penalty, directional derivative)
      // nor a value evaluation at the trial point is needed (D-053). The trial point's evaluation is the next
      // derivative pass (EvaluationFailure if non-finite) or, after the last iteration without final_linearization,
      // the caller's independent check (the MPC's gate). The iterate is the same as with the old trial evaluation.
      for (int k = 0; k <= N_; ++k) {
        const auto ks = static_cast<std::size_t>(k);
        problem_.integrate(k, xs[ks], qp_sol_.x[ks], xs_trial_[ks]);
        if (k < N_) us_trial_[ks].noalias() = us[ks] + qp_sol_.u[ks];
      }
      accepted = true;
    }
    // Powell's penalty update: mu_k = max(kappa |lambda_k|, (mu_{k-1} + kappa |lambda_k|) / 2), floored at
    // penalty_min. Exact-penalty theory needs mu > |lambda|; unlike a monotone mu, multipliers from a
    // poor initial guess do not inflate mu (and the merit's rounding noise) for the whole solve.
    double phi0 = 0.0, D = 0.0, noise0 = 0.0;
    if (settings.line_search) {
      const double lam = settings.penalty_factor * multiplierNorm();
      penalty = std::max({settings.penalty_min, lam, 0.5 * (penalty + lam)});
      double hard0 = 0.0, soft0 = 0.0;
      phi0 = merit(x_init, xs, us, evals_, penalty, &hard0, &soft0, &noise0);
      // Directional derivative estimate D = g'd - mu h(z) + sum_soft z (s_QP - s(z)).
      D = -penalty * hard0;
      for (int k = 0; k <= N_; ++k) {
        const auto ks = static_cast<std::size_t>(k);
        const StageQp& s = qp_.stage(k);
        D += s.q.dot(qp_sol_.x[ks]) + s.r.dot(qp_sol_.u[ks]);
        for (int j = 0; j < dims_[ks].ns; ++j) D += s.zl(j) * qp_sol_.sl[ks](j) + s.zu(j) * qp_sol_.su[ks](j);
      }
      D -= soft0;  // soft0 includes the quadratic slack terms: a conservative (more negative) estimate
      info.merit_before = phi0;
      info.directional_derivative = D;
    }
    for (int b = 0; settings.line_search && b <= settings.max_backtracks; ++b) {
      for (int k = 0; k <= N_; ++k) {
        const auto ks = static_cast<std::size_t>(k);
        tangent_[ks].noalias() = alpha * qp_sol_.x[ks];
        problem_.integrate(k, xs[ks], tangent_[ks], xs_trial_[ks]);
        if (k < N_) us_trial_[ks].noalias() = us[ks] + alpha * qp_sol_.u[ks];
      }
      const auto t_eval = Clock::now();
      const bool trial_ok = evaluateAll(xs_trial_, us_trial_, false, evals_trial_);
      const double eval_us = usSince(t_eval);
      tm.evaluate_values += eval_us;
      tm.line_search -= eval_us;  // reported separately
      ++tm.evaluations_values;
      if (trial_ok) {
        double noise1 = 0.0;
        const double phi = merit(x_init, xs_trial_, us_trial_, evals_trial_, penalty, nullptr, nullptr, &noise1);
        // Armijo with an explicit floating-point noise allowance: near convergence the predicted
        // decrease (~|alpha D|) falls below the rounding error of evaluating phi, which is bounded by
        // eps times the magnitude of the summed terms (MATHEMATICS.md §4).
        const double noise = 1e2 * std::numeric_limits<double>::epsilon() * (std::max(noise0, noise1) + 1.0);
        if (phi <= phi0 + settings.armijo * alpha * D + noise) {
          accepted = true;
          info.merit = phi;
          info.backtracks = b;
          break;
        }
      }
      alpha *= settings.backtrack;
    }
    tm.line_search += usSince(t);
    info.alpha = accepted ? alpha : 0.0;
    info.penalty = penalty;
    if (!accepted) {
      log_.push_back(info);
      result.status = SqpStatus::LineSearchFailure;
      result.iterations = it;
      result.time_total_us = usSince(t_total);
      return result;
    }
    for (int k = 0; k <= N_; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      xs[ks].swap(xs_trial_[ks]);
      if (k < N_) us[ks].swap(us_trial_[ks]);
    }

    // ---- linearize at the new iterate; NLP residuals with the latest multipliers -----------------
    result.iterations = it + 1;
    if (it + 1 == settings.max_iterations && !settings.final_linearization) {
      // No linearization at the returned iterate (D-053): the caller certifies it; a later solve() starts from it.
      info.time_us = usSince(t_iteration);
      log_.push_back(info);
      result.status = SqpStatus::IterationLimit;
      result.stop = StopReason::IterationCap;
      result.residuals_valid = false;
      result.time_total_us = usSince(t_total);
      return result;
    }
    t = Clock::now();
    const bool ok = evaluateAll(xs, us, true, evals_);
    tm.evaluate_derivatives += usSince(t);
    ++tm.evaluations_derivatives;
    if (!ok) {
      log_.push_back(info);
      result.status = SqpStatus::EvaluationFailure;
      result.iterations = it + 1;
      result.time_total_us = usSince(t_total);
      return result;
    }
    t = Clock::now();
    linearize(x_init, xs, us, settings.regularization);
    tm.linearize += usSince(t);
    t = Clock::now();
    info.nlp = nlpResiduals(kEqualityTol);
    double hard = 0.0, soft = 0.0;
    merit(x_init, xs, us, evals_, penalty, &hard, &soft, nullptr);
    double cost = soft;
    for (const auto& e : evals_) cost += e.cost;
    info.nlp.cost = cost;
    tm.residuals += usSince(t);

    t = Clock::now();
    info.time_us = usSince(t_iteration);
    log_.push_back(info);
    tm.logging += usSince(t);
    result.residuals = info.nlp;
    result.residuals_valid = true;
    const NlpResiduals& r = info.nlp;
    longest_iteration_us = std::max(longest_iteration_us, usSince(t_iteration));
    if (r.finite && r.stationarity <= settings.tol_stationarity && r.maxPrimal() <= settings.tol_primal &&
        r.dual <= settings.tol_dual && r.complementarity <= settings.tol_complementarity) {
      result.status = SqpStatus::Converged;
      result.stop = StopReason::Converged;
      result.time_total_us = usSince(t_total);
      return result;
    }
    if (it + 1 >= settings.min_iterations && r.finite && r.maxPrimal() <= settings.rti_primal_threshold &&
        r.stationarity <= settings.rti_stationarity_threshold) {
      result.status = SqpStatus::IterationLimit;
      result.stop = StopReason::Residual;
      result.time_total_us = usSince(t_total);
      return result;
    }
  }
  result.status = SqpStatus::IterationLimit;
  result.stop = StopReason::IterationCap;
  result.time_total_us = usSince(t_total);
  return result;
}

void shiftTrajectory(std::vector<VectorXd>& xs, std::vector<VectorXd>& us) {
  for (std::size_t k = 0; k + 1 < xs.size(); ++k) xs[k] = xs[k + 1];
  for (std::size_t k = 0; k + 1 < us.size(); ++k) us[k] = us[k + 1];
}

}  // namespace hc::ocp
