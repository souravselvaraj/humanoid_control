// One-stage integrators of the centroidal dynamics (D-066) through the OCP: closed forms against an independent adaptive
// integration, orders of convergence, and analytic Jacobians against finite differences on the manifold.
#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_interface/reference_integrator.hpp"
#include "humanoid_model/robot_model.hpp"
#include "support/fd_check.hpp"

#include <gtest/gtest.h>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>

#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace hc;
using Eigen::VectorXd;
using mpc::Integrator;
using model::Side;

namespace {
const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  return r;
}
std::unique_ptr<mpc::CentroidalOcp> problem(Integrator i, double dt) {
  mpc::CentroidalSettings s;
  s.N = 2;
  s.dt = dt;
  s.integrator = i;
  auto p = std::make_unique<mpc::CentroidalOcp>(robot(), s);
  const VectorXd q = robot().standingConfiguration();
  pinocchio::Data d(robot().model());
  pinocchio::framesForwardKinematics(robot().model(), d, q);
  p->setAnchor(Side::Left, d.oMf[robot().soleFrame(Side::Left)]);
  p->setAnchor(Side::Right, d.oMf[robot().soleFrame(Side::Right)]);
  const VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(q);
  p->setStateReference(x);
  p->setInputReference(p->gravityCompensation(x));
  return p;
}
struct Sample {
  VectorXd x, u;
};
// Walking-like states and inputs: CoM velocity to 0.5 m/s, angular momentum/m to 0.05 m^2/s, joint rates to 3 rad/s.
Sample sample(std::mt19937& rng, const mpc::CentroidalOcp& p, bool single) {
  std::uniform_real_distribution<double> n(-1.0, 1.0);
  Sample s;
  VectorXd x0 = mpc::CentroidalOcp::stateFromConfiguration(robot().standingConfiguration()), dx(35);
  for (int i = 0; i < 35; ++i) dx(i) = 0.25 * n(rng);
  for (int i = 0; i < 3; ++i) {
    dx(i) = 0.5 * n(rng);
    dx(3 + i) = 0.05 * n(rng);
  }
  p.integrate(0, x0, dx, s.x);
  s.u.setZero(35);
  for (int i = 0; i < 2; ++i) {
    if (single && i == 1) continue;
    const double fz = (single ? 1.0 : 0.5) * robot().mass() * 9.81 * (1.0 + 0.3 * n(rng));
    s.u.segment<3>(6 * i) << 0.2 * fz * n(rng), 0.2 * fz * n(rng), fz;
    s.u.segment<3>(6 * i + 3) << 0.02 * fz * n(rng), 0.06 * fz * n(rng), 3.0 * n(rng);
  }
  for (int j = 0; j < 23; ++j) s.u(12 + j) = 3.0 * n(rng);
  return s;
}
VectorXd stepOf(const mpc::CentroidalOcp& p, const Sample& s) {
  ocp::StageEvaluation e;
  e.allocate(p.structure(0), 36, 35);
  p.evaluate(0, s.x, s.u, false, e);
  return e.f;
}
std::array<double, 5> errorOf(const mpc::CentroidalOcp& p, const VectorXd& a, const VectorXd& b) {
  VectorXd d;
  p.difference(0, a, b, d);
  return {d.head<3>().norm(), d.segment<3>(3).norm(), d.segment<3>(6).norm(), d.segment<3>(9).norm(), d.tail<23>().lpNorm<Eigen::Infinity>()};
}
}  // namespace

// With the loaded soles at rest, CoM velocity, angular momentum and joints after a stage are exact for Analytic and Hybrid;
// the base position is wrong only through the rotation (its CoM is exact).
TEST(CentroidalStep, ClosedFormsMatchTheIndependentIntegrator) {
  std::mt19937 rng(5);
  mpc::ReferenceIntegrator ref(robot());
  auto analytic = problem(Integrator::Analytic, 0.02), hybrid = problem(Integrator::Hybrid, 0.02);
  for (int t = 0; t < 8; ++t) {
    const Sample s = sample(rng, *hybrid, t % 2 == 0);
    const VectorXd y = ref.integrate(s.x, s.u, 0.02, mpc::ReferenceIntegrator::FootPoint::Fixed);
    for (const auto* p : {analytic.get(), hybrid.get()}) {
      const VectorXd f = stepOf(*p, s);
      const auto e = errorOf(*p, y, f);
      EXPECT_LT(e[0], 1e-11);
      EXPECT_LT(e[1], 1e-11);
      EXPECT_LT(e[4], 1e-11);
      pinocchio::Data d(robot().model());
      const Eigen::Vector3d ca = pinocchio::centerOfMass(robot().model(), d, VectorXd(f.tail(30)));
      const Eigen::Vector3d cb = pinocchio::centerOfMass(robot().model(), d, VectorXd(y.tail(30)));
      EXPECT_LT((ca - cb).norm(), 1e-10);
    }
  }
}

// Local error of the base rotation: O(T^2) for Euler and Analytic, O(T^3) for Midpoint and Hybrid.
TEST(CentroidalStep, OrdersOfConvergence) {
  mpc::ReferenceIntegrator ref(robot());
  const double dts[] = {0.02, 0.01, 0.005};
  for (Integrator i : {Integrator::Euler, Integrator::Midpoint, Integrator::Analytic, Integrator::Hybrid}) {
    double err[3] = {0, 0, 0};
    for (int k = 0; k < 3; ++k) {
      auto p = problem(i, dts[k]);
      std::mt19937 rng(11);
      const bool fixed = i == Integrator::Analytic || i == Integrator::Hybrid;  // their model of the foot
      for (int t = 0; t < 6; ++t) {
        const Sample s = sample(rng, *p, t % 2 == 0);
        const VectorXd y = ref.integrate(s.x, s.u, dts[k], fixed ? mpc::ReferenceIntegrator::FootPoint::Fixed : mpc::ReferenceIntegrator::FootPoint::Kinematic);
        err[k] = std::max(err[k], errorOf(*p, y, stepOf(*p, s))[3]);
      }
    }
    const double o1 = std::log2(err[0] / err[1]), o2 = std::log2(err[1] / err[2]);
    std::printf("  [%-8s] rotation error after one stage %.2e / %.2e / %.2e rad at 20 / 10 / 5 ms: order %.2f, %.2f\n", mpc::toString(i), err[0], err[1], err[2], o1, o2);
    const double expected = i == Integrator::Midpoint || i == Integrator::Hybrid ? 3.0 : 2.0;
    EXPECT_NEAR(o2, expected, 0.25) << mpc::toString(i);
  }
}

class CentroidalStepJacobians : public ::testing::TestWithParam<Integrator> {};
INSTANTIATE_TEST_SUITE_P(Integrators, CentroidalStepJacobians, ::testing::Values(Integrator::Midpoint, Integrator::Analytic, Integrator::Hybrid),
                         [](const auto& i) { return std::string(mpc::toString(i.param)); });
TEST_P(CentroidalStepJacobians, MatchFiniteDifferencesOnTheManifold) {
  std::mt19937 rng(7);
  auto p = problem(GetParam(), 0.02);
  p->setStance(1, true, false);
  for (int t = 0; t < 4; ++t) {
    const Sample s = sample(rng, *p, t % 2 == 1);
    SCOPED_TRACE("sample " + std::to_string(t));
    test::checkStage(*p, t % 2, s.x, s.u, 2e-6);
  }
  // The value path (line search, gate) and the derivative path give the same step, bit for bit.
  const Sample s = sample(rng, *p, false);
  ocp::StageEvaluation e;
  e.allocate(p->structure(0), 36, 35);
  p->evaluate(0, s.x, s.u, true, e);
  EXPECT_EQ((e.f - stepOf(*p, s)).lpNorm<Eigen::Infinity>(), 0.0);
}
