// Finite-difference check of a NonlinearOcp stage (shared by the derivative tests): dynamics Jacobians
// on the manifold (central differences through integrate/difference), cost gradients, constraint
// Jacobians, box-row coordinates, and symmetry/PSD of the Gauss-Newton Hessian.
#pragma once

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"

#include <gtest/gtest.h>

#include <Eigen/Dense>

#include <algorithm>

namespace hc::test {

using Eigen::MatrixXd;
using Eigen::VectorXd;

inline double relErr(const MatrixXd& a, const MatrixXd& b) { return (a - b).norm() / std::max(1.0, b.norm()); }

inline void checkStage(const ocp::NonlinearOcp& p, int k, const VectorXd& x, const VectorXd& u, double tol, double eps = 1e-6) {
  const auto& s = p.structure(k);
  const int N = p.horizon();
  const int nxq1 = k < N ? p.structure(k + 1).nxq : 0, ndx1 = k < N ? p.structure(k + 1).ndx : 0;
  ocp::StageEvaluation e0, ep, em;
  e0.allocate(s, nxq1, ndx1); ep.allocate(s, nxq1, ndx1); em.allocate(s, nxq1, ndx1);
  p.evaluate(k, x, u, true, e0);
  VectorXd dx = VectorXd::Zero(s.ndx), xp(s.nxq), xm(s.nxq), tp(ndx1), tm(ndx1);

  MatrixXd Fx(ndx1, s.ndx), Gx(s.ng, s.ndx);
  VectorXd gx(s.ndx);
  for (int i = 0; i < s.ndx; ++i) {
    dx.setZero(); dx(i) = eps; p.integrate(k, x, dx, xp);
    dx(i) = -eps; p.integrate(k, x, dx, xm);
    p.evaluate(k, xp, u, false, ep);
    p.evaluate(k, xm, u, false, em);
    if (k < N) {
      p.difference(k + 1, e0.f, ep.f, tp);
      p.difference(k + 1, e0.f, em.f, tm);
      Fx.col(i) = (tp - tm) / (2 * eps);
    }
    gx(i) = (ep.cost - em.cost) / (2 * eps);
    if (s.ng > 0) Gx.col(i) = (ep.g - em.g) / (2 * eps);
    // Box values move with their tangent coordinate only.
    for (std::size_t j = 0; j < s.idxbx.size(); ++j) {
      const double dxb = (ep.xb(static_cast<Eigen::Index>(j)) - em.xb(static_cast<Eigen::Index>(j))) / (2 * eps);
      EXPECT_NEAR(dxb, s.idxbx[j] == i ? 1.0 : 0.0, 1e-6) << "xb " << j << " wrt tangent " << i;
    }
  }
  if (k < N) {
    EXPECT_LE(relErr(e0.Fx, Fx), tol) << "Fx stage " << k << "\nanalytic\n" << e0.Fx << "\nFD\n" << Fx;
  }
  EXPECT_LE(relErr(e0.gx, gx), tol) << "gx stage " << k;
  if (s.ng > 0) {
    EXPECT_LE(relErr(e0.Gx, Gx), tol) << "Gx stage " << k;
  }

  if (s.nu > 0) {
    MatrixXd Fu(ndx1, s.nu), Gu(s.ng, s.nu);
    VectorXd gu(s.nu), up(s.nu), um(s.nu);
    for (int i = 0; i < s.nu; ++i) {
      up = u; up(i) += eps; um = u; um(i) -= eps;
      p.evaluate(k, x, up, false, ep);
      p.evaluate(k, x, um, false, em);
      p.difference(k + 1, e0.f, ep.f, tp);
      p.difference(k + 1, e0.f, em.f, tm);
      Fu.col(i) = (tp - tm) / (2 * eps);
      gu(i) = (ep.cost - em.cost) / (2 * eps);
      if (s.ng > 0) Gu.col(i) = (ep.g - em.g) / (2 * eps);
    }
    EXPECT_LE(relErr(e0.Fu, Fu), tol) << "Fu stage " << k;
    EXPECT_LE(relErr(e0.gu, gu), tol) << "gu stage " << k;
    if (s.ng > 0) {
      EXPECT_LE(relErr(e0.Gu, Gu), tol) << "Gu stage " << k;
    }
  }
  // Gauss-Newton Hessian: symmetric positive semidefinite.
  const int n = s.ndx + s.nu;
  MatrixXd H(n, n);
  H << e0.Huu, e0.Hux, e0.Hux.transpose(), e0.Hxx;
  EXPECT_LE((H - H.transpose()).norm(), 1e-12 * std::max(1.0, H.norm()));
  EXPECT_GE(Eigen::SelfAdjointEigenSolver<MatrixXd>(H).eigenvalues().minCoeff(), -1e-10);
}


}  // namespace hc::test
