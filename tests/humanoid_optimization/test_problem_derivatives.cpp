// M1: finite-difference validation of every derivative the SQP consumes, on the correct manifold.
//   Fx(:, i) ~ [F(x (+) eps e_i, u) (-) F(x, u) - F(x (+) -eps e_i, u) (-) F(x, u)] / (2 eps)
//   Fu, cost gradients, constraint Jacobians and the difference Jacobian analogously (central FD).
// Gauss-Newton Hessians are approximations and are only checked for symmetry and PSD.
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"
#include "support/problems/attitude.hpp"
#include "support/problems/pendulum.hpp"
#include "support/problems/relaxed_barrier.hpp"
#include "support/fd_check.hpp"
#include "support/so3.hpp"

#include <Eigen/Eigenvalues>

#include <random>

using namespace hc;
using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace {
using test::relErr;

void checkManifold(const ocp::NonlinearOcp& p, int k, const VectorXd& x0, const VectorXd& x1, double tol) {
  const auto& s = p.structure(k);
  // Round trip: x0 (+) (x1 (-) x0) == x1 (compared in the tangent space).
  VectorXd d(s.ndx), back(s.nxq), r(s.ndx);
  p.difference(k, x0, x1, d);
  p.integrate(k, x0, d, back);
  p.difference(k, x1, back, r);
  EXPECT_LE(r.norm(), 1e-10);
  // Difference Jacobian wrt a tangent perturbation of x1.
  MatrixXd J(s.ndx, s.ndx), Jfd(s.ndx, s.ndx);
  p.differenceJacobian(k, x0, x1, J);
  const double eps = 1e-6;
  VectorXd e = VectorXd::Zero(s.ndx), x1p(s.nxq), x1m(s.nxq), dp(s.ndx), dm(s.ndx);
  for (int i = 0; i < s.ndx; ++i) {
    e.setZero(); e(i) = eps; p.integrate(k, x1, e, x1p);
    e(i) = -eps; p.integrate(k, x1, e, x1m);
    p.difference(k, x0, x1p, dp);
    p.difference(k, x0, x1m, dm);
    Jfd.col(i) = (dp - dm) / (2 * eps);
  }
  EXPECT_LE(relErr(J, Jfd), tol) << "difference Jacobian\nanalytic\n" << J << "\nFD\n" << Jfd;
}

}  // namespace

TEST(ProblemDerivatives, So3Identities) {
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> ud(-1.0, 1.0);
  for (int t = 0; t < 50; ++t) {
    // Log inverts Exp only for |phi| < pi; angles up to 3.0 rad plus the small-angle branch.
    Eigen::Vector3d phi = Eigen::Vector3d(ud(rng), ud(rng), ud(rng)).normalized();
    phi *= (t < 5 ? 1e-7 : 3.0 * (0.5 * ud(rng) + 0.5));
    EXPECT_LE((test::so3::Log(test::so3::Exp(phi)) - phi).norm(), 1e-9);
    EXPECT_LE((test::so3::JrInv(phi) * test::so3::Jr(phi) - Eigen::Matrix3d::Identity()).norm(), 1e-9);
    // Exp(phi + d) ~ Exp(phi) Exp(Jr(phi) d)
    const Eigen::Vector3d dlt(1e-6, -2e-6, 1.5e-6);
    const Eigen::Matrix3d lhs = test::so3::Exp(phi + dlt);
    const Eigen::Matrix3d rhs = test::so3::Exp(phi) * test::so3::Exp(test::so3::Jr(phi) * dlt);
    EXPECT_LE((lhs - rhs).norm(), 1e-10);
  }
}

TEST(ProblemDerivatives, PendulumJacobiansMatchFiniteDifferences) {
  test::PendulumOptions o;
  o.N = 5;
  o.terminal_equality = true;
  const test::Pendulum p(o);
  std::mt19937 rng(2);
  std::uniform_real_distribution<double> ud(-1.0, 1.0);
  for (int t = 0; t < 20; ++t) {
    for (int k = 0; k <= o.N; ++k) {
      VectorXd x(2), u(p.structure(k).nu);
      x << M_PI * ud(rng), 3.0 * ud(rng);
      if (u.size()) u(0) = 2.0 * ud(rng);
      test::checkStage(p, k, x, u, 1e-6);
    }
  }
}

TEST(ProblemDerivatives, AttitudeJacobiansMatchFiniteDifferencesOnSo3) {
  test::AttitudeOptions o;
  o.N = 3;
  const test::Attitude p(o);
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> ud(-1.0, 1.0);
  auto randomState = [&] {
    VectorXd x(7);
    const Eigen::Vector3d phi(2.0 * ud(rng), 2.0 * ud(rng), 2.0 * ud(rng));
    test::Attitude::setRotation(test::so3::Exp(phi), x);
    x.tail<3>() << 1.5 * ud(rng), 1.5 * ud(rng), 1.5 * ud(rng);
    return x;
  };
  for (int t = 0; t < 20; ++t) {
    for (int k = 0; k <= o.N; ++k) {
      VectorXd u(p.structure(k).nu);
      for (int i = 0; i < u.size(); ++i) u(i) = 0.2 * ud(rng);
      test::checkStage(p, k, randomState(), u, 1e-6);
    }
    checkManifold(p, 1, randomState(), randomState(), 1e-6);
  }
}

// O3 reference decorator: barrier gradients (both the log branch and the quadratic extension) match
// finite differences; the Gauss-Newton Hessian stays symmetric PSD.
TEST(ProblemDerivatives, RelaxedBarrierGradientsMatchFiniteDifferences) {
  test::PendulumOptions o;
  o.N = 5;
  const test::Pendulum inner(o);
  for (double delta : {0.05, 5.0}) {
    const test::RelaxedBarrierOcp p(inner, {0.1, delta});
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> ud(-1.0, 1.0);
    for (int t = 0; t < 20; ++t) {
      for (int k = 0; k <= o.N; ++k) {
        VectorXd x(2), u(p.structure(k).nu);
        x << M_PI * ud(rng), 3.0 * ud(rng);
        if (u.size()) u(0) = 1.9 * ud(rng);
        test::checkStage(p, k, x, u, 1e-6);
      }
    }
  }
}
