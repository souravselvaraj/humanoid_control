#include "humanoid_optimization/ocp/ocp_qp.hpp"

#include "humanoid_common/worker_pool.hpp"

#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <sstream>

namespace hc::ocp {

namespace {

std::vector<int> iota(int n) {
  std::vector<int> v(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) v[static_cast<std::size_t>(i)] = i;
  return v;
}

}  // namespace

OcpQp::OcpQp(std::vector<StageDims> dims) : dims_(std::move(dims)) {
  const int n_stages = static_cast<int>(dims_.size());
  stages_.resize(dims_.size());
  for (int k = 0; k < n_stages; ++k) {
    const StageDims& d = dims_[static_cast<std::size_t>(k)];
    const int nx_next = (k + 1 < n_stages) ? dims_[static_cast<std::size_t>(k + 1)].nx : 0;
    StageQp& s = stages_[static_cast<std::size_t>(k)];
    s.A = MatrixXd::Zero(nx_next, d.nx);
    s.B = MatrixXd::Zero(nx_next, d.nu);
    s.b = VectorXd::Zero(nx_next);
    s.Q = MatrixXd::Zero(d.nx, d.nx);
    s.S = MatrixXd::Zero(d.nu, d.nx);
    s.R = MatrixXd::Zero(d.nu, d.nu);
    s.q = VectorXd::Zero(d.nx);
    s.r = VectorXd::Zero(d.nu);
    s.idxbu = iota(d.nbu);
    s.idxbx = iota(d.nbx);
    s.lbu = VectorXd::Zero(d.nbu);
    s.ubu = VectorXd::Zero(d.nbu);
    s.lbx = VectorXd::Zero(d.nbx);
    s.ubx = VectorXd::Zero(d.nbx);
    s.C = MatrixXd::Zero(d.ng, d.nx);
    s.D = MatrixXd::Zero(d.ng, d.nu);
    s.lg = VectorXd::Zero(d.ng);
    s.ug = VectorXd::Zero(d.ng);
    s.mask_lbu = VectorXd::Ones(d.nbu);
    s.mask_ubu = VectorXd::Ones(d.nbu);
    s.mask_lbx = VectorXd::Ones(d.nbx);
    s.mask_ubx = VectorXd::Ones(d.nbx);
    s.mask_lg = VectorXd::Ones(d.ng);
    s.mask_ug = VectorXd::Ones(d.ng);
    s.idxs = iota(d.ns);
    s.Zl = VectorXd::Zero(d.ns);
    s.Zu = VectorXd::Zero(d.ns);
    s.zl = VectorXd::Zero(d.ns);
    s.zu = VectorXd::Zero(d.ns);
  }
  x0_ = VectorXd::Zero(dims_.empty() ? 0 : dims_[0].nx);
}

std::string OcpQp::validateStructure() const {
  std::ostringstream err;
  const int n_stages = static_cast<int>(dims_.size());
  if (n_stages < 2) err << "horizon must be >= 1; ";
  if (n_stages >= 1) {
    if (dims_[0].nbx != 0) err << "stage 0 must have nbx == 0 (x0 is eliminated); ";
    if (dims_.back().nu != 0) err << "terminal stage must have nu == 0; ";
    if (x0_.size() != dims_[0].nx) err << "x0 size mismatch; ";
  }
  for (int k = 0; k < n_stages; ++k) {
    const StageDims& d = dims_[static_cast<std::size_t>(k)];
    const StageQp& s = stages_[static_cast<std::size_t>(k)];
    const int nx_next = (k + 1 < n_stages) ? dims_[static_cast<std::size_t>(k + 1)].nx : 0;
    auto check = [&](const char* name, Eigen::Index rows, Eigen::Index cols, int er, int ec) {
      if (rows != er || cols != ec) err << "stage " << k << ": " << name << " is " << rows << "x" << cols
                                        << ", expected " << er << "x" << ec << "; ";
    };
    check("A", s.A.rows(), s.A.cols(), nx_next, d.nx);
    check("B", s.B.rows(), s.B.cols(), nx_next, d.nu);
    check("b", s.b.rows(), 1, nx_next, 1);
    check("Q", s.Q.rows(), s.Q.cols(), d.nx, d.nx);
    check("S", s.S.rows(), s.S.cols(), d.nu, d.nx);
    check("R", s.R.rows(), s.R.cols(), d.nu, d.nu);
    check("q", s.q.rows(), 1, d.nx, 1);
    check("r", s.r.rows(), 1, d.nu, 1);
    check("C", s.C.rows(), s.C.cols(), d.ng, d.nx);
    check("D", s.D.rows(), s.D.cols(), d.ng, d.nu);
    for (const VectorXd* v : {&s.lbu, &s.ubu, &s.mask_lbu, &s.mask_ubu})
      if (v->size() != d.nbu) err << "stage " << k << ": box-u vector size; ";
    for (const VectorXd* v : {&s.lbx, &s.ubx, &s.mask_lbx, &s.mask_ubx})
      if (v->size() != d.nbx) err << "stage " << k << ": box-x vector size; ";
    for (const VectorXd* v : {&s.lg, &s.ug, &s.mask_lg, &s.mask_ug})
      if (v->size() != d.ng) err << "stage " << k << ": general-row vector size; ";
    for (const VectorXd* v : {&s.Zl, &s.Zu, &s.zl, &s.zu})
      if (v->size() != d.ns) err << "stage " << k << ": soft vector size; ";
    if (static_cast<int>(s.idxbu.size()) != d.nbu || static_cast<int>(s.idxbx.size()) != d.nbx ||
        static_cast<int>(s.idxs.size()) != d.ns)
      err << "stage " << k << ": index list size; ";
    for (int i : s.idxbu) if (i < 0 || i >= d.nu) err << "stage " << k << ": idxbu out of range; ";
    for (int i : s.idxbx) if (i < 0 || i >= d.nx) err << "stage " << k << ": idxbx out of range; ";
    for (int i : s.idxs) if (i < 0 || i >= d.nbu + d.nbx + d.ng) err << "stage " << k << ": idxs out of range; ";
  }
  return err.str();
}

OcpQpSolution::OcpQpSolution(const std::vector<StageDims>& dims) {
  const std::size_t n = dims.size();
  x.resize(n); u.resize(n); pi.resize(n > 0 ? n - 1 : 0);
  lam_lbu.resize(n); lam_ubu.resize(n); lam_lbx.resize(n); lam_ubx.resize(n);
  lam_lg.resize(n); lam_ug.resize(n); sl.resize(n); su.resize(n); lam_ls.resize(n); lam_us.resize(n);
  for (std::size_t k = 0; k < n; ++k) {
    const StageDims& d = dims[k];
    x[k] = VectorXd::Zero(d.nx);
    u[k] = VectorXd::Zero(d.nu);
    if (k + 1 < n) pi[k] = VectorXd::Zero(dims[k + 1].nx);
    lam_lbu[k] = VectorXd::Zero(d.nbu); lam_ubu[k] = VectorXd::Zero(d.nbu);
    lam_lbx[k] = VectorXd::Zero(d.nbx); lam_ubx[k] = VectorXd::Zero(d.nbx);
    lam_lg[k] = VectorXd::Zero(d.ng); lam_ug[k] = VectorXd::Zero(d.ng);
    sl[k] = VectorXd::Zero(d.ns); su[k] = VectorXd::Zero(d.ns);
    lam_ls[k] = VectorXd::Zero(d.ns); lam_us[k] = VectorXd::Zero(d.ns);
  }
}

void OcpQpSolution::setZero() {
  for (auto* group : {&x, &u, &pi, &lam_lbu, &lam_ubu, &lam_lbx, &lam_ubx, &lam_lg, &lam_ug, &sl, &su, &lam_ls, &lam_us})
    for (auto& v : *group) v.setZero();
}

StageView makeStageView(const OcpQp& qp, int k) {
  const StageQp& s = qp.stage(k);
  StageView v;
  v.dims = qp.dims(k);
  v.nx_next = k < qp.horizon() ? qp.dims(k + 1).nx : 0;
  v.A = s.A.data(); v.B = s.B.data(); v.b = s.b.data();
  v.Q = s.Q.data(); v.S = s.S.data(); v.R = s.R.data(); v.q = s.q.data(); v.r = s.r.data();
  v.idxbu = s.idxbu.data(); v.idxbx = s.idxbx.data();
  v.lbu = s.lbu.data(); v.ubu = s.ubu.data(); v.lbx = s.lbx.data(); v.ubx = s.ubx.data();
  v.mask_lbu = s.mask_lbu.data(); v.mask_ubu = s.mask_ubu.data();
  v.mask_lbx = s.mask_lbx.data(); v.mask_ubx = s.mask_ubx.data();
  v.C = s.C.data(); v.D = s.D.data(); v.lg = s.lg.data(); v.ug = s.ug.data();
  v.mask_lg = s.mask_lg.data(); v.mask_ug = s.mask_ug.data();
  v.idxs = s.idxs.data();
  v.Zl = s.Zl.data(); v.Zu = s.Zu.data(); v.zl = s.zl.data(); v.zu = s.zu.data();
  return v;
}

SolutionView makeSolutionView(OcpQpSolution& sol, int k) {
  const auto ks = static_cast<std::size_t>(k);
  SolutionView v;
  v.x = sol.x[ks].data(); v.u = sol.u[ks].data();
  v.pi = ks < sol.pi.size() ? sol.pi[ks].data() : nullptr;
  v.lam_lbu = sol.lam_lbu[ks].data(); v.lam_ubu = sol.lam_ubu[ks].data();
  v.lam_lbx = sol.lam_lbx[ks].data(); v.lam_ubx = sol.lam_ubx[ks].data();
  v.lam_lg = sol.lam_lg[ks].data(); v.lam_ug = sol.lam_ug[ks].data();
  v.sl = sol.sl[ks].data(); v.su = sol.su[ks].data();
  v.lam_ls = sol.lam_ls[ks].data(); v.lam_us = sol.lam_us[ks].data();
  return v;
}

double KktResiduals::maxPrimal() const { return std::max({dynamics, initial_state, equality, primal}); }

bool satisfies(const KktResiduals& r, const KktTolerances& tol) {
  return r.finite && r.stationarity <= tol.stationarity && r.maxPrimal() <= tol.primal && r.dual <= tol.dual &&
         r.complementarity <= tol.complementarity;
}

KktChecker::KktChecker(const std::vector<StageDims>& dims) {
  stage_res_.resize(dims.size());
  gu_.resize(dims.size());
  gx_.resize(dims.size());
  for (std::size_t k = 0; k < dims.size(); ++k) {
    gu_[k] = VectorXd::Zero(dims[k].nu);
    gx_[k] = VectorXd::Zero(dims[k].nx);
  }
  au_ = gu_;
  ax_ = gx_;
}

// Stage k's residuals (maxima) and objective terms (D-053: stage-local, so stages may run on a worker pool; reads the
// previous stage's dynamics multiplier only).
void KktChecker::computeStage(int k, const OcpQp& qp, const OcpQpSolution& sol, double equality_tol, KktResiduals& res) {
  res = KktResiduals{};
  const int N = qp.horizon();
  const StageDims& d = qp.dims(k);
  const StageQp& s = qp.stage(k);
  const auto ks = static_cast<std::size_t>(k);
  const VectorXd& u = sol.u[ks];
  const VectorXd& x = sol.x[ks];
  VectorXd& gu = gu_[ks];
  VectorXd& gx = gx_[ks];

  VectorXd& au = au_[ks];
  VectorXd& ax = ax_[ks];
  if (with_scale_) {
    for (int i = 0; i < d.nu; ++i)
      au(i) = s.R.row(i).cwiseAbs().dot(u.cwiseAbs()) + s.S.row(i).cwiseAbs().dot(x.cwiseAbs()) + std::abs(s.r(i));
    for (int i = 0; i < d.nx; ++i)
      ax(i) = s.Q.row(i).cwiseAbs().dot(x.cwiseAbs()) + s.S.col(i).cwiseAbs().dot(u.cwiseAbs()) + std::abs(s.q(i));
    if (k < N) {
      for (int i = 0; i < d.nu; ++i) au(i) += s.B.col(i).cwiseAbs().dot(sol.pi[ks].cwiseAbs());
      for (int i = 0; i < d.nx; ++i) ax(i) += s.A.col(i).cwiseAbs().dot(sol.pi[ks].cwiseAbs());
    }
    if (k > 0) ax += sol.pi[ks - 1].cwiseAbs();
  }
  // Cost gradient and objective, written element-wise to avoid temporaries.
  for (int i = 0; i < d.nu; ++i) {
    const double Ru = s.R.row(i).dot(u), Sx = s.S.row(i).dot(x);
    gu(i) = Ru + Sx + s.r(i);
    res.objective += u(i) * (0.5 * Ru + Sx) + s.r(i) * u(i);
  }
  for (int i = 0; i < d.nx; ++i) {
    const double Qx = s.Q.row(i).dot(x), Stu = s.S.col(i).dot(u);
    gx(i) = Qx + Stu + s.q(i);
    res.objective += 0.5 * x(i) * Qx + s.q(i) * x(i);
  }
  // Dynamics multipliers.
  if (k < N) {
    const VectorXd& pi = sol.pi[ks];
    for (int i = 0; i < d.nu; ++i) gu(i) += s.B.col(i).dot(pi);
    for (int i = 0; i < d.nx; ++i) gx(i) += s.A.col(i).dot(pi);
    const VectorXd& xn = sol.x[ks + 1];
    for (int i = 0; i < static_cast<int>(s.b.size()); ++i) {
      const double r = s.A.row(i).dot(x) + s.B.row(i).dot(u) + s.b(i) - xn(i);
      res.dynamics = std::max(res.dynamics, std::abs(r));
    }
  }
  if (k > 0) gx -= sol.pi[ks - 1];

  // Constraint rows: [box-u | box-x | general].
  const int nrows = d.nbu + d.nbx + d.ng;
  for (int row = 0; row < nrows; ++row) {
    double v, lb, ub, mlb, mub, llb, lub;
    if (row < d.nbu) {
      const int i = row;
      v = u(s.idxbu[static_cast<std::size_t>(i)]);
      lb = s.lbu(i); ub = s.ubu(i); mlb = s.mask_lbu(i); mub = s.mask_ubu(i);
      llb = sol.lam_lbu[ks](i); lub = sol.lam_ubu[ks](i);
    } else if (row < d.nbu + d.nbx) {
      const int i = row - d.nbu;
      v = x(s.idxbx[static_cast<std::size_t>(i)]);
      lb = s.lbx(i); ub = s.ubx(i); mlb = s.mask_lbx(i); mub = s.mask_ubx(i);
      llb = sol.lam_lbx[ks](i); lub = sol.lam_ubx[ks](i);
    } else {
      const int i = row - d.nbu - d.nbx;
      v = s.C.row(i).dot(x) + s.D.row(i).dot(u);
      lb = s.lg(i); ub = s.ug(i); mlb = s.mask_lg(i); mub = s.mask_ug(i);
      llb = sol.lam_lg[ks](i); lub = sol.lam_ug[ks](i);
    }
    // Contribution of the active sides to stationarity: d v/dz * (m_ub lam_ub - m_lb lam_lb).
    const double net = mub * lub - mlb * llb;
    if (net != 0.0) {
      if (row < d.nbu) {
        gu(s.idxbu[static_cast<std::size_t>(row)]) += net;
        if (with_scale_) au(s.idxbu[static_cast<std::size_t>(row)]) += std::abs(net);
      } else if (row < d.nbu + d.nbx) {
        gx(s.idxbx[static_cast<std::size_t>(row - d.nbu)]) += net;
        if (with_scale_) ax(s.idxbx[static_cast<std::size_t>(row - d.nbu)]) += std::abs(net);
      } else {
        const int i = row - d.nbu - d.nbx;
        for (int j = 0; j < d.nu; ++j) gu(j) += s.D(i, j) * net;
        for (int j = 0; j < d.nx; ++j) gx(j) += s.C(i, j) * net;
        if (with_scale_) {
          for (int j = 0; j < d.nu; ++j) au(j) += std::abs(s.D(i, j) * net);
          for (int j = 0; j < d.nx; ++j) ax(j) += std::abs(s.C(i, j) * net);
        }
      }
    }
    // Soft slack of this row, if any (linear search: ns is small; no allocation).
    int soft = -1;
    for (int j = 0; j < d.ns; ++j) if (s.idxs[static_cast<std::size_t>(j)] == row) { soft = j; break; }
    const double sl = soft >= 0 ? sol.sl[ks](soft) : 0.0;
    const double su = soft >= 0 ? sol.su[ks](soft) : 0.0;

    const bool is_equality = mlb != 0.0 && mub != 0.0 && std::abs(ub - lb) <= equality_tol;
    if (is_equality && soft < 0) {
      res.equality = std::max(res.equality, std::abs(v - lb));
      continue;  // the net multiplier is free; no per-side sign or complementarity condition
    }
    if (mlb != 0.0) {
      const double t = v + sl - lb;
      res.primal = std::max(res.primal, std::max(0.0, -t));
      res.dual = std::max(res.dual, std::max(0.0, -llb));
      res.complementarity = std::max(res.complementarity, std::abs(llb * t));
    }
    if (mub != 0.0) {
      const double t = ub + su - v;
      res.primal = std::max(res.primal, std::max(0.0, -t));
      res.dual = std::max(res.dual, std::max(0.0, -lub));
      res.complementarity = std::max(res.complementarity, std::abs(lub * t));
    }
    if (soft >= 0) {
      // Slack stationarity, sign and complementarity with the slack lower bound (s >= 0).
      const double lls = sol.lam_ls[ks](soft), lus = sol.lam_us[ks](soft);
      const double gsl = s.Zl(soft) * sl + s.zl(soft) - mlb * llb - lls;
      const double gsu = s.Zu(soft) * su + s.zu(soft) - mub * lub - lus;
      res.stationarity = std::max({res.stationarity, std::abs(gsl), std::abs(gsu)});
      res.primal = std::max({res.primal, std::max(0.0, -sl), std::max(0.0, -su)});
      res.dual = std::max({res.dual, std::max(0.0, -lls), std::max(0.0, -lus)});
      res.complementarity = std::max({res.complementarity, std::abs(lls * sl), std::abs(lus * su)});
      res.objective += 0.5 * s.Zl(soft) * sl * sl + s.zl(soft) * sl + 0.5 * s.Zu(soft) * su * su + s.zu(soft) * su;
    }
  }

  res.stationarity = std::max(res.stationarity, gu.size() > 0 ? gu.lpNorm<Eigen::Infinity>() : 0.0);
  if (k > 0) res.stationarity = std::max(res.stationarity, gx.size() > 0 ? gx.lpNorm<Eigen::Infinity>() : 0.0);
  if (with_scale_) {
    if (au.size() > 0) res.stationarity_scale = std::max(res.stationarity_scale, au.maxCoeff());
    if (k > 0 && ax.size() > 0) res.stationarity_scale = std::max(res.stationarity_scale, ax.maxCoeff());
  }
  res.finite = res.finite && u.allFinite() && x.allFinite();
}

KktResiduals KktChecker::compute(const OcpQp& qp, const OcpQpSolution& sol, double equality_tol) {
  KktResiduals res;
  const int N = qp.horizon();
  auto body = [&](int k) { computeStage(k, qp, sol, equality_tol, stage_res_[static_cast<std::size_t>(k)]); };
  if (pool_ != nullptr) pool_->run(N + 1, body);
  else
    for (int k = 0; k <= N; ++k) body(k);
  // Reduction in stage order: maxima are exact; the objective is the sum of the per-stage sums (diagnostic only).
  for (int k = 0; k <= N; ++k) {
    const KktResiduals& r = stage_res_[static_cast<std::size_t>(k)];
    res.stationarity = std::max(res.stationarity, r.stationarity);
    res.dynamics = std::max(res.dynamics, r.dynamics);
    res.equality = std::max(res.equality, r.equality);
    res.primal = std::max(res.primal, r.primal);
    res.dual = std::max(res.dual, r.dual);
    res.complementarity = std::max(res.complementarity, r.complementarity);
    res.stationarity_scale = std::max(res.stationarity_scale, r.stationarity_scale);
    res.objective += r.objective;
    res.finite = res.finite && r.finite;
  }
  if (qp.x0().size() > 0) res.initial_state = (sol.x[0] - qp.x0()).lpNorm<Eigen::Infinity>();
  res.finite = res.finite && std::isfinite(res.stationarity) && std::isfinite(res.objective) &&
               std::isfinite(res.dynamics) && std::isfinite(res.primal);
  return res;
}

std::vector<DroppedRow> maskDependentEqualityRows(OcpQp& qp, double rel_tol) {
  std::vector<DroppedRow> dropped;
  for (int k = 0; k <= qp.horizon(); ++k) {
    StageQp& s = qp.stage(k);
    const StageDims& d = qp.dims(k);
    std::vector<int> eq;
    for (int i = 0; i < d.ng; ++i)
      if (s.mask_lg(i) != 0.0 && s.mask_ug(i) != 0.0 && s.lg(i) == s.ug(i)) eq.push_back(i);
    if (eq.size() < 2) continue;
    // Columns of Mt are the active equality rows [C_i D_i]^T.
    MatrixXd Mt(d.nx + d.nu, static_cast<Eigen::Index>(eq.size()));
    for (std::size_t j = 0; j < eq.size(); ++j) {
      Mt.col(static_cast<Eigen::Index>(j)).head(d.nx) = s.C.row(eq[j]).transpose();
      Mt.col(static_cast<Eigen::Index>(j)).tail(d.nu) = s.D.row(eq[j]).transpose();
    }
    const Eigen::ColPivHouseholderQR<MatrixXd> qr(Mt);
    const auto& R = qr.matrixR();
    const double r00 = std::abs(R(0, 0));
    Eigen::Index rank = 0;
    const Eigen::Index n = std::min(Mt.rows(), Mt.cols());
    while (rank < n && std::abs(R(rank, rank)) > rel_tol * r00) ++rank;
    const auto& perm = qr.colsPermutation().indices();
    for (Eigen::Index j = rank; j < Mt.cols(); ++j) {
      const int row = eq[static_cast<std::size_t>(perm(j))];
      s.mask_lg(row) = 0.0;
      s.mask_ug(row) = 0.0;
      dropped.push_back({k, row});
    }
  }
  return dropped;
}

double equalityResidual(const OcpQp& qp, const OcpQpSolution& sol, const DroppedRow& r) {
  const StageQp& s = qp.stage(r.stage);
  const auto k = static_cast<std::size_t>(r.stage);
  return std::abs(s.C.row(r.row).dot(sol.x[k]) + s.D.row(r.row).dot(sol.u[k]) - s.lg(r.row));
}

KktResiduals computeKktResiduals(const OcpQp& qp, const OcpQpSolution& sol, double equality_tol) {
  KktChecker checker(qp.allDims());
  return checker.compute(qp, sol, equality_tol);
}

}  // namespace hc::ocp
