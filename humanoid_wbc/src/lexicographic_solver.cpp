#include "humanoid_wbc/lexicographic_solver.hpp"

#include <Eigen/QR>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace hc::wbc {

const char* toString(LexStatus s) {
  switch (s) {
    case LexStatus::Ok: return "Ok";
    case LexStatus::InconsistentEqualities: return "InconsistentEqualities";
    case LexStatus::FirstLevelQpFailure: return "FirstLevelQpFailure";
    case LexStatus::LaterLevelQpFailure: return "LaterLevelQpFailure";
  }
  return "?";
}

int nullSpaceAndParticular(const Eigen::MatrixXd& M, const Eigen::VectorXd* b, double rank_tol, Eigen::MatrixXd& N, Eigen::VectorXd* x,
                           NullSpaceWork& w) {
  const Eigen::Index n = M.cols(), m = M.rows();
  if (m == 0) {
    N.setIdentity(n, n);
    if (x) x->setZero(n);
    return 0;
  }
  // M^T P = Q R  =>  M = P R^T Q^T. Rank r from |R_ii| > rank_tol |R_00|.
  w.Mt = M.transpose();
  w.qr.compute(w.Mt);
  const auto& QR = w.qr.matrixQR();
  const double r00 = QR.rows() > 0 ? std::abs(QR(0, 0)) : 0.0;
  int r = 0;
  const int kmax = static_cast<int>(std::min(n, m));
  while (r < kmax && std::abs(QR(r, r)) > rank_tol * std::max(r00, 1e-300)) ++r;
  w.Q.resize(n, n);
  w.qr.householderQ().evalTo(w.Q, w.hws);  // n x n, with a reused workspace
  N = w.Q.rightCols(n - r);
  if (x && b) {
    // M x = b  <=>  R^T Q^T x = P^T b. With w = Q^T x: R11^T w1 = (P^T b)[0:r], w2 = 0 (minimum norm).
    w.pb.noalias() = w.qr.colsPermutation().transpose() * (*b);
    w.w1 = w.pb.head(r);
    QR.topLeftCorner(r, r).triangularView<Eigen::Upper>().transpose().solveInPlace(w.w1);
    x->noalias() = w.Q.leftCols(r) * w.w1;
  }
  return r;
}

int nullSpaceAndParticular(const Eigen::MatrixXd& M, const Eigen::VectorXd& b, double rank_tol, Eigen::MatrixXd& N, Eigen::VectorXd* x) {
  NullSpaceWork w;
  return nullSpaceAndParticular(M, &b, rank_tol, N, x, w);
}

struct LexicographicSolver::Level {
  Eigen::MatrixXd X, H, Cn, Nnew, Nout;  // Nout = N_in Nnew: the basis after this level (preservation)
  Eigen::VectorXd g, lb, ub, y, Cz, res;
  NullSpaceWork ns;
  std::unique_ptr<qp::DenseQpBackend> backend;
};

LexicographicSolver::LexicographicSolver(std::unique_ptr<qp::DenseQpBackend> backend, LexSettings s)
    : backend_(std::move(backend)), phase1_(qp::makeDenseQpBackend("hpipm", qp::DenseQpSettings{1e-9, 100, 3})), s_(s) {}

LexicographicSolver::LexicographicSolver(const std::string& backend, qp::DenseQpSettings qp, LexSettings s)
    : backend_(qp::makeDenseQpBackend(backend, qp)), backend_name_(backend), qp_settings_(qp),
      phase1_(qp::makeDenseQpBackend("hpipm", qp::DenseQpSettings{1e-9, 100, 3})), s_(s) {}

LexicographicSolver::~LexicographicSolver() = default;

// Phase 1 on the first level's reduced inequalities (Cn_ y in [lb_, ub_], y = 0 at zbar): variables (y, t),
// rows normalized by ||Cn_i|| so that t is a distance in the scaled variables. A tiny proximal term makes
// the Hessian positive definite; it moves t* by O(delta |y*|^2), far below classify_tol.
void LexicographicSolver::classifyFirstLevelFailure(const Eigen::MatrixXd& Cn, const Eigen::VectorXd& lb, const Eigen::VectorXd& ub,
                                                    LexInfo& info) {
  const Eigen::Index k = Cn.cols(), m = Cn.rows();
  constexpr double delta = 1e-10;
  H1_.setZero(k + 1, k + 1);
  H1_.diagonal().setConstant(delta);
  g1_.setZero(k + 1);
  g1_(k) = 1.0;
  C1_.setZero(2 * m + 1, k + 1);
  l1_.setConstant(2 * m + 1, -qp::kInf);
  u1_.setConstant(2 * m + 1, qp::kInf);
  rown_.resize(m);
  for (Eigen::Index i = 0; i < m; ++i) {
    const double nrm = Cn.row(i).norm();
    rown_(i) = nrm;
    if (nrm <= 0.0) continue;  // constant row on the equality manifold: decided by zbar alone (checked below)
    if (ub(i) < qp::kInf) {  // Cn_i y - nrm t <= ub_i
      C1_.row(2 * i).head(k) = Cn.row(i) / nrm;
      C1_(2 * i, k) = -1.0;
      u1_(2 * i) = ub(i) / nrm;
    }
    if (lb(i) > -qp::kInf) {  // Cn_i y + nrm t >= lb_i
      C1_.row(2 * i + 1).head(k) = Cn.row(i) / nrm;
      C1_(2 * i + 1, k) = 1.0;
      l1_(2 * i + 1) = lb(i) / nrm;
    }
  }
  C1_(2 * m, k) = 1.0;  // t >= 0
  l1_(2 * m) = 0.0;
  y1_.setZero(k + 1);
  const qp::DenseQpInfo qi = phase1_->solve(H1_, g1_, C1_, l1_, u1_, y1_);
  if (!qi.ok) return;  // unclassified (hard_infeasibility stays < 0)
  info.hard_infeasibility = std::max(0.0, y1_(k));
  info.hard_set_infeasible = info.hard_infeasibility > s_.classify_tol;
  // Most violated row of C at z = zbar + N y (units of C).
  for (Eigen::Index i = 0; i < m; ++i) {
    const double ci = Cn.row(i).dot(y1_.head(k));
    const double viol = std::max({0.0, lb(i) - ci, ci - ub(i)});
    if (viol > info.worst_row_violation) {
      info.worst_row_violation = viol;
      info.worst_row = static_cast<int>(i);
    }
  }
}

const LexInfo& LexicographicSolver::solve(const Eigen::MatrixXd& E, const Eigen::VectorXd& e, const Eigen::MatrixXd& C,
                                          const Eigen::VectorXd& l, const Eigen::VectorXd& u, const std::vector<WeightedRows>& levels,
                                          Eigen::VectorXd& z) {
  const auto t0 = std::chrono::steady_clock::now();
  LexInfo& info = info_;
  info.status = LexStatus::Ok;
  info.failed_level = -1;
  info.equality_rank = 0;
  info.equality_residual = info.inequality_violation = 0.0;
  info.hard_infeasibility = -1.0;
  info.hard_set_infeasible = false;
  info.worst_row = -1;
  info.worst_row_violation = 0.0;
  info.levels.clear();  // keeps its capacity
  // ---- hard equalities: z = zbar + N y ----------------------------------------------------------------
  info.equality_rank = nullSpaceAndParticular(E, &e, s_.rank_tol, N0_, &zbar_, ns_eq_);
  if (E.rows() > 0) {
    eres_.noalias() = E * zbar_;
    eres_ -= e;
  }
  const double eres = E.rows() > 0 ? eres_.lpNorm<Eigen::Infinity>() : 0.0;
  const double escale = std::max(1.0, E.rows() > 0 ? e.lpNorm<Eigen::Infinity>() : 0.0);
  if (eres > s_.consistency_tol * escale) {
    info.status = LexStatus::InconsistentEqualities;
    info.equality_residual = eres;
    z = zbar_;
    info.total_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    return info;
  }
  // ---- levels -------------------------------------------------------------------------------------------
  while (lv_.size() < levels.size()) {  // grows once (allocation only then)
    lv_.push_back(std::make_unique<Level>());
    if (!backend_name_.empty()) lv_.back()->backend = qp::makeDenseQpBackend(backend_name_, qp_settings_);
  }
  const Eigen::MatrixXd* N = &N0_;
  for (std::size_t k = 0; k < levels.size(); ++k) {
    const WeightedRows& L = levels[k];
    Level& W = *lv_[k];
    LevelInfo li;
    li.rows = static_cast<int>(L.B.rows());
    li.dof_before = static_cast<int>(N->cols());
    if (N->cols() == 0 || L.B.rows() == 0) {  // nothing left to choose, or empty level
      li.dof_after = li.dof_before;
      if (L.B.rows() > 0) {
        W.res.noalias() = L.B * zbar_;
        W.res -= L.r;
        li.residual = W.res.norm();
      }
      info.levels.push_back(li);
      continue;
    }
    W.X.noalias() = L.B * (*N);  // rows x k
    // Regularize only the directions this level does not determine (Z = null(X)): the level's objective
    // is optimized exactly on range(X^T) (no bias on achievable tasks), while H stays positive definite
    // so the solver is not left with flat directions next to active inequalities. Z is also the
    // preservation basis used below.
    nullSpaceAndParticular(W.X, nullptr, s_.rank_tol, W.Nnew, nullptr, W.ns);
    W.H.noalias() = W.X.transpose() * W.X;
    W.H.noalias() += s_.epsilon * W.Nnew * W.Nnew.transpose();
    W.res.noalias() = L.B * zbar_;
    W.res -= L.r;
    W.g.noalias() = W.X.transpose() * W.res;
    W.Cn.noalias() = C * (*N);
    W.Cz.noalias() = C * zbar_;
    W.lb.resize(C.rows());
    W.ub.resize(C.rows());
    for (Eigen::Index i = 0; i < C.rows(); ++i) {
      W.lb(i) = l(i) <= -qp::kInf ? -qp::kInf : l(i) - W.Cz(i);
      W.ub(i) = u(i) >= qp::kInf ? qp::kInf : u(i) - W.Cz(i);
      if (k > 0) {
        // zbar solves the previous level, so it satisfies every bound up to that QP's tolerance. Keep y = 0
        // feasible: a violation already present (<= inherited_tol) is not "repaired" by demanding the
        // impossible (an active row whose direction the previous level fixed has C_i N = 0 here).
        if (W.lb(i) > 0.0 && W.lb(i) <= s_.inherited_tol) W.lb(i) = 0.0;
        if (W.ub(i) < 0.0 && W.ub(i) >= -s_.inherited_tol) W.ub(i) = 0.0;
      }
      if (W.Cn.row(i).lpNorm<Eigen::Infinity>() <= 1e-12 * std::max(1.0, C.row(i).lpNorm<Eigen::Infinity>())) {
        W.lb(i) = -qp::kInf;  // constant on this level's search set: nothing to decide
        W.ub(i) = qp::kInf;
      }
    }
    W.y.setZero(N->cols());
    qp::DenseQpBackend& backend = W.backend ? *W.backend : *backend_;
    const qp::DenseQpInfo qi = backend.solve(W.H, W.g, W.Cn, W.lb, W.ub, W.y);
    li.qp_ok = qi.ok;
    li.qp_status = qi.status;
    li.qp_iterations = qi.iterations;
    li.qp_us = qi.solve_us;
    if (!qi.ok) {
      info.status = k == 0 ? LexStatus::FirstLevelQpFailure : LexStatus::LaterLevelQpFailure;
      info.failed_level = static_cast<int>(k);
      if (k == 0 && s_.classify_failures) classifyFirstLevelFailure(W.Cn, W.lb, W.ub, info);
      li.dof_after = li.dof_before;
      li.residual = W.res.norm();  // at the previous levels' solution
      info.levels.push_back(li);
      break;  // keep zbar: the solution of the levels before (hard constraints and their optima hold)
    }
    zbar_.noalias() += (*N) * W.y;
    W.res.noalias() = L.B * zbar_;
    W.res -= L.r;
    li.residual = W.res.norm();
    // Preserve this level exactly: restrict to null(B N).
    W.Nout.noalias() = (*N) * W.Nnew;
    N = &W.Nout;
    li.dof_after = static_cast<int>(N->cols());
    info.levels.push_back(li);
  }
  z = zbar_;
  if (E.rows() > 0) {
    eres_.noalias() = E * z;
    eres_ -= e;
    info.equality_residual = eres_.lpNorm<Eigen::Infinity>();
  }
  if (C.rows() > 0) {
    Cz_.noalias() = C * z;
    double v = 0.0;
    for (Eigen::Index i = 0; i < C.rows(); ++i) {
      if (l(i) > -qp::kInf) v = std::max(v, l(i) - Cz_(i));
      if (u(i) < qp::kInf) v = std::max(v, Cz_(i) - u(i));
    }
    info.inequality_violation = v;
  }
  info.total_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
  return info;
}

}  // namespace hc::wbc
