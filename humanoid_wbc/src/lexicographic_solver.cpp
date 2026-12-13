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

int nullSpaceAndParticular(const Eigen::MatrixXd& M, const Eigen::VectorXd& b, double rank_tol, Eigen::MatrixXd& N, Eigen::VectorXd* x) {
  const Eigen::Index n = M.cols(), m = M.rows();
  if (m == 0) {
    N = Eigen::MatrixXd::Identity(n, n);
    if (x) x->setZero(n);
    return 0;
  }
  // M^T P = Q R  =>  M = P R^T Q^T. Rank r from |R_ii| > rank_tol |R_00|.
  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(M.transpose());
  const double r00 = qr.matrixQR().rows() > 0 ? std::abs(qr.matrixQR()(0, 0)) : 0.0;
  int r = 0;
  const int kmax = static_cast<int>(std::min(n, m));
  while (r < kmax && std::abs(qr.matrixQR()(r, r)) > rank_tol * std::max(r00, 1e-300)) ++r;
  const Eigen::MatrixXd Q = qr.householderQ();  // n x n
  N = Q.rightCols(n - r);
  if (x) {
    // M x = b  <=>  R^T Q^T x = P^T b. With w = Q^T x: R11^T w1 = (P^T b)[0:r], w2 = 0 (minimum norm).
    const Eigen::VectorXd pb = qr.colsPermutation().transpose() * b;
    Eigen::VectorXd w1 = pb.head(r);
    qr.matrixQR().topLeftCorner(r, r).triangularView<Eigen::Upper>().transpose().solveInPlace(w1);
    *x = Q.leftCols(r) * w1;
  }
  return r;
}

LexicographicSolver::LexicographicSolver(std::unique_ptr<qp::DenseQpBackend> backend, LexSettings s)
    : backend_(std::move(backend)), phase1_(qp::makeDenseQpBackend("hpipm", qp::DenseQpSettings{1e-9, 100, 3})), s_(s) {}

// Phase 1 on the first level's reduced inequalities (Cn_ y in [lb_, ub_], y = 0 at zbar): variables (y, t),
// rows normalized by ||Cn_i|| so that t is a distance in the scaled variables. A tiny proximal term makes
// the Hessian positive definite; it moves t* by O(delta |y*|^2), far below classify_tol.
void LexicographicSolver::classifyFirstLevelFailure(const Eigen::MatrixXd& C, LexInfo& info) {
  const Eigen::Index k = Cn_.cols(), m = Cn_.rows();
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
    const double nrm = Cn_.row(i).norm();
    rown_(i) = nrm;
    if (nrm <= 0.0) continue;  // constant row on the equality manifold: decided by zbar alone (checked below)
    if (ub_(i) < qp::kInf) {  // Cn_i y - nrm t <= ub_i
      C1_.row(2 * i).head(k) = Cn_.row(i) / nrm;
      C1_(2 * i, k) = -1.0;
      u1_(2 * i) = ub_(i) / nrm;
    }
    if (lb_(i) > -qp::kInf) {  // Cn_i y + nrm t >= lb_i
      C1_.row(2 * i + 1).head(k) = Cn_.row(i) / nrm;
      C1_(2 * i + 1, k) = 1.0;
      l1_(2 * i + 1) = lb_(i) / nrm;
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
    const double ci = Cn_.row(i).dot(y1_.head(k));
    const double viol = std::max({0.0, lb_(i) - ci, ci - ub_(i)});
    if (viol > info.worst_row_violation) {
      info.worst_row_violation = viol;
      info.worst_row = static_cast<int>(i);
    }
  }
  (void)C;
}

LexInfo LexicographicSolver::solve(const Eigen::MatrixXd& E, const Eigen::VectorXd& e, const Eigen::MatrixXd& C, const Eigen::VectorXd& l,
                                   const Eigen::VectorXd& u, const std::vector<WeightedRows>& levels, Eigen::VectorXd& z) {
  const auto t0 = std::chrono::steady_clock::now();
  LexInfo info;
  const Eigen::Index n = E.cols();
  // ---- hard equalities: z = zbar + N y ----------------------------------------------------------------
  info.equality_rank = nullSpaceAndParticular(E, e, s_.rank_tol, N_, &zbar_);
  const double eres = E.rows() > 0 ? (E * zbar_ - e).lpNorm<Eigen::Infinity>() : 0.0;
  const double escale = std::max(1.0, E.rows() > 0 ? e.lpNorm<Eigen::Infinity>() : 0.0);
  if (eres > s_.consistency_tol * escale) {
    info.status = LexStatus::InconsistentEqualities;
    info.equality_residual = eres;
    z = zbar_;
    info.total_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    return info;
  }
  // ---- levels -------------------------------------------------------------------------------------------
  for (std::size_t k = 0; k < levels.size(); ++k) {
    const WeightedRows& L = levels[k];
    LevelInfo li;
    li.rows = static_cast<int>(L.B.rows());
    li.dof_before = static_cast<int>(N_.cols());
    if (N_.cols() == 0 || L.B.rows() == 0) {  // nothing left to choose, or empty level
      li.dof_after = li.dof_before;
      li.residual = L.B.rows() > 0 ? (L.B * zbar_ - L.r).norm() : 0.0;
      info.levels.push_back(li);
      continue;
    }
    X_.noalias() = L.B * N_;  // rows x k
    // Regularize only the directions this level does not determine (Z = null(X)): the level's objective
    // is optimized exactly on range(X^T) (no bias on achievable tasks), while H stays positive definite
    // so the solver is not left with flat directions next to active inequalities. Z is also the
    // preservation basis used below.
    nullSpaceAndParticular(X_, Eigen::VectorXd::Zero(X_.rows()), s_.rank_tol, Nnew_, nullptr);
    H_.noalias() = X_.transpose() * X_;
    H_.noalias() += s_.epsilon * (Nnew_ * Nnew_.transpose());
    g_.noalias() = X_.transpose() * (L.B * zbar_ - L.r);
    Cn_.noalias() = C * N_;
    Cz_.noalias() = C * zbar_;
    lb_.resize(C.rows());
    ub_.resize(C.rows());
    for (Eigen::Index i = 0; i < C.rows(); ++i) {
      lb_(i) = l(i) <= -qp::kInf ? -qp::kInf : l(i) - Cz_(i);
      ub_(i) = u(i) >= qp::kInf ? qp::kInf : u(i) - Cz_(i);
      if (k > 0) {
        // zbar solves the previous level, so it satisfies every bound up to that QP's tolerance. Keep y = 0
        // feasible: a violation already present (<= inherited_tol) is not "repaired" by demanding the
        // impossible (an active row whose direction the previous level fixed has C_i N = 0 here).
        if (lb_(i) > 0.0 && lb_(i) <= s_.inherited_tol) lb_(i) = 0.0;
        if (ub_(i) < 0.0 && ub_(i) >= -s_.inherited_tol) ub_(i) = 0.0;
      }
      if (Cn_.row(i).lpNorm<Eigen::Infinity>() <= 1e-12 * std::max(1.0, C.row(i).lpNorm<Eigen::Infinity>())) {
        lb_(i) = -qp::kInf;  // constant on this level's search set: nothing to decide
        ub_(i) = qp::kInf;
      }
    }
    y_.setZero(N_.cols());
    const qp::DenseQpInfo qi = backend_->solve(H_, g_, Cn_, lb_, ub_, y_);
    li.qp_ok = qi.ok;
    li.qp_status = qi.status;
    li.qp_iterations = qi.iterations;
    li.qp_us = qi.solve_us;
    if (!qi.ok) {
      info.status = k == 0 ? LexStatus::FirstLevelQpFailure : LexStatus::LaterLevelQpFailure;
      info.failed_level = static_cast<int>(k);
      if (k == 0 && s_.classify_failures) classifyFirstLevelFailure(C, info);
      li.dof_after = li.dof_before;
      li.residual = (L.B * zbar_ - L.r).norm();
      info.levels.push_back(li);
      break;  // keep zbar: the solution of the levels before (hard constraints and their optima hold)
    }
    zbar_.noalias() += N_ * y_;
    li.residual = (L.B * zbar_ - L.r).norm();
    // Preserve this level exactly: restrict to null(B N).
    N_ = N_ * Nnew_;
    li.dof_after = static_cast<int>(N_.cols());
    info.levels.push_back(li);
  }
  z = zbar_;
  info.equality_residual = E.rows() > 0 ? (E * z - e).lpNorm<Eigen::Infinity>() : 0.0;
  if (C.rows() > 0) {
    Cz_.noalias() = C * z;
    double v = 0.0;
    for (Eigen::Index i = 0; i < C.rows(); ++i) {
      if (l(i) > -qp::kInf) v = std::max(v, l(i) - Cz_(i));
      if (u(i) < qp::kInf) v = std::max(v, Cz_(i) - u(i));
    }
    info.inequality_violation = v;
  }
  (void)n;
  info.total_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
  return info;
}

}  // namespace hc::wbc
