#include "humanoid_wbc/sensitivity.hpp"

#include <Eigen/QR>

#include <cmath>
#include <stdexcept>

namespace hc::wbc {

WbcProblemData WbcProblemData::capture(const WholeBodyController::ProblemView& p) {
  if (p.levels->size() != 1) throw std::invalid_argument("WBC sensitivity: the weighted (single-level) problem only");
  const WeightedRows& L = p.levels->front();
  WbcProblemData d;
  d.H = L.B.transpose() * L.B;
  d.g = L.B.transpose() * L.r;
  d.E = *p.Es;
  d.e = *p.e;
  d.C = *p.Cs;
  d.l = *p.l;
  d.u = *p.u;
  d.D = *p.D;
  d.z = *p.zs;
  return d;
}

std::vector<signed char> activeRows(const WbcProblemData& p, double tol) {
  const Eigen::VectorXd c = p.C * p.z;
  std::vector<signed char> a(static_cast<std::size_t>(c.size()), 0);
  for (Eigen::Index i = 0; i < c.size(); ++i) {
    if (p.u(i) < qp::kInf && p.u(i) - c(i) <= tol * (1.0 + std::abs(p.u(i)))) a[static_cast<std::size_t>(i)] = 1;
    else if (p.l(i) > -qp::kInf && c(i) - p.l(i) <= tol * (1.0 + std::abs(p.l(i)))) a[static_cast<std::size_t>(i)] = -1;
  }
  return a;
}

Eigen::VectorXd fixedActiveSetSensitivity(const WbcProblemData& p, const Eigen::VectorXd& dg, const Eigen::VectorXd& de,
                                          const std::vector<signed char>& active, int* rank, int* rows) {
  const Eigen::Index n = p.H.rows(), me = p.E.rows();
  Eigen::Index ma = 0;
  for (signed char s : active) ma += s != 0;
  Eigen::MatrixXd A(me + ma, n);
  Eigen::VectorXd b = Eigen::VectorXd::Zero(me + ma);
  A.topRows(me) = p.E;
  b.head(me) = de;
  Eigen::Index r = me;
  for (std::size_t i = 0; i < active.size(); ++i)
    if (active[i] != 0) A.row(r++) = p.C.row(static_cast<Eigen::Index>(i));
  // Null-space method: dz = dz_p + N w, N^T H N w = N^T (dg - H dz_p). The rank-revealing factorization of A^T tolerates
  // dependent active rows (e.g. the four friction rows of a sole at its zero-force apex).
  const Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod(A);
  const Eigen::VectorXd zp = cod.solve(b);
  const Eigen::Index rk = cod.rank();
  if (rank != nullptr) *rank = static_cast<int>(rk);
  if (rows != nullptr) *rows = static_cast<int>(A.rows());
  if (rk == n) return zp;
  const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(A.transpose());
  const Eigen::MatrixXd Q = qr.householderQ() * Eigen::MatrixXd::Identity(n, n);
  const Eigen::MatrixXd N = Q.rightCols(n - rk);
  const Eigen::MatrixXd Hn = N.transpose() * p.H * N;
  const Eigen::VectorXd gn = N.transpose() * (dg - p.H * zp);
  return zp + N * Hn.ldlt().solve(gn);
}

}  // namespace hc::wbc
