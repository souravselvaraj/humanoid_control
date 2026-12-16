// One-stage integrators of the centroidal dynamics (D-066) through the OCP: closed forms against an independent adaptive
// integration, orders of convergence, and analytic Jacobians against finite differences on the manifold.
#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_interface/reference_integrator.hpp"
#include "humanoid_model/robot_model.hpp"
#include "support/fd_check.hpp"

#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/spatial/explog.hpp>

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

// When is the closed form exact? If and only if the wrench is constant about a point fixed in the world, whatever the foot
// does meanwhile. Held about the moving sole point or in the sole's axes it is not; the differences follow the bounds
//   |d ell| <= T^2/(2 m) |p_dot| |f|   and, in the sole's axes,   |d v_c| <= T^2/(2 m) |w| |f|   (sole speed p_dot, rate w),
// to leading order in T.
TEST(CentroidalStep, TheClosedFormIsExactForWrenchesHeldAboutAFixedPoint) {
  using Foot = mpc::ReferenceIntegrator::FootPoint;
  std::mt19937 rng(21);
  mpc::ReferenceIntegrator ref(robot());
  const double T = 0.02, m = robot().mass();
  auto p = problem(Integrator::Hybrid, T);
  pinocchio::Data d(robot().model());
  double moved = 0.0, turned = 0.0, kin = 0.0, body = 0.0, body_v = 0.0;
  for (int t = 0; t < 12; ++t) {
    const Sample s = sample(rng, *p, t % 2 == 0);
    const VectorXd f = stepOf(*p, s);
    const auto sole = p->soleState(s.x, s.u);
    const pinocchio::SE3 before = sole.pose[0];
    pinocchio::framesForwardKinematics(robot().model(), d, VectorXd(f.tail(30)));
    const pinocchio::SE3 after = d.oMf[robot().soleFrame(Side::Left)];
    moved = std::max(moved, (after.translation() - before.translation()).norm());
    turned = std::max(turned, pinocchio::log3(Eigen::Matrix3d(before.rotation().transpose() * after.rotation())).norm());
    // The loaded foot translates and rotates freely here; the closed form is still exact for the fixed point ...
    const auto e = errorOf(*p, ref.integrate(s.x, s.u, T, Foot::Fixed), f);
    EXPECT_LT(e[0], 1e-11);
    EXPECT_LT(e[1], 1e-11);
    // ... and not for the two others, within the bounds.
    double bound = 0.0, bound_v = 0.0, bound_t = 0.0;
    for (int i = 0; i < 2; ++i) {
      const double force = s.u.segment<3>(6 * i).norm(), rate = sole.velocity[i].tail<3>().norm();
      bound += 0.5 * T * T / m * sole.velocity[i].head<3>().norm() * force;
      bound_v += 0.5 * T * T / m * rate * force;
      bound_t += 0.5 * T * T / m * rate * ((sole.pose[i].translation() - sole.com).norm() * force + s.u.segment<3>(6 * i + 3).norm());
    }
    const auto k = errorOf(*p, ref.integrate(s.x, s.u, T, Foot::Kinematic), f), b = errorOf(*p, ref.integrate(s.x, s.u, T, Foot::Body), f);
    EXPECT_LE(k[0], 1e-11);
    EXPECT_LE(k[1], 1.15 * bound);
    EXPECT_LE(b[0], 1.15 * bound_v);
    EXPECT_LE(b[1], 1.15 * (bound + bound_t));
    kin = std::max(kin, k[1]);
    body = std::max(body, b[1]);
    body_v = std::max(body_v, b[0]);
  }
  std::printf("  [exactness] the loaded sole moved up to %.0f mm and turned up to %.0f mrad in a stage; closed form against: fixed point < 1e-11; moving "
              "point %.1e m^2/s; sole axes %.1e m^2/s and %.1e m/s\n", 1e3 * moved, 1e3 * turned, kin, body, body_v);
  EXPECT_GT(moved, 0.01);
  EXPECT_GT(turned, 0.03);
  EXPECT_GT(kin, 1e-5);  // the distinction is real
}

// The same physical wrench stated about another fixed point, or resolved in another fixed frame, gives the same step.
TEST(CentroidalStep, TheClosedFormDoesNotDependOnTheWrenchCoordinates) {
  std::mt19937 rng(22);
  auto p = problem(Integrator::Hybrid, 0.02);
  for (int t = 0; t < 6; ++t) {
    const Sample s = sample(rng, *p, t % 2 == 0);
    const auto sole = p->soleState(s.x, s.u);
    mpc::StageStart a;
    a.com = sole.com;
    a.sole[0] = sole.pose[0].translation();
    a.sole[1] = sole.pose[1].translation();
    const Eigen::Vector3d l0 = mpc::CentroidalStep::angularMomentum(0.02, robot().mass(), a, s.x, s.u);
    // about the world origin (a spatial wrench), and about a point 10 cm away from the sole
    for (const bool origin : {true, false}) {
      mpc::StageStart b = a;
      VectorXd u = s.u;
      for (int i = 0; i < 2; ++i) {
        b.sole[i] = origin ? Eigen::Vector3d(0, 0, 0) : Eigen::Vector3d(a.sole[i] + Eigen::Vector3d(0.1, -0.05, 0.02));
        u.segment<3>(6 * i + 3) += (a.sole[i] - b.sole[i]).cross(Eigen::Vector3d(u.segment<3>(6 * i)));
      }
      EXPECT_LT((mpc::CentroidalStep::angularMomentum(0.02, robot().mass(), b, s.x, u) - l0).norm(), 1e-13);
    }
    // resolved in the sole's axes at the start and back
    VectorXd u = s.u;
    for (int i = 0; i < 2; ++i) {
      const Eigen::Matrix3d R = sole.pose[i].rotation();
      const Eigen::Vector3d fl = R.transpose() * u.segment<3>(6 * i), tl = R.transpose() * u.segment<3>(6 * i + 3);
      u.segment<3>(6 * i) = R * fl;
      u.segment<3>(6 * i + 3) = R * tl;
    }
    EXPECT_LT((mpc::CentroidalStep::angularMomentum(0.02, robot().mass(), a, s.x, u) - l0).norm(), 1e-13);
  }
}

// Contact switches. With constant inputs two half stages are one stage (the closed forms are a flow), so a switch at a stage
// boundary costs nothing. A switch inside a stage is exact only if the stage is split there; giving the whole stage one mode
// (the MPC assigns the mode at the stage's midpoint) puts the foot's force on for up to T/2 too long or too short.
TEST(CentroidalStep, SwitchesInsideAStageAreExactOnlyWhenTheStageIsSplit) {
  using Foot = mpc::ReferenceIntegrator::FootPoint;
  std::mt19937 rng(23);
  mpc::ReferenceIntegrator ref(robot());
  const double T = 0.02, m = robot().mass();
  auto whole = problem(Integrator::Hybrid, T);
  double snapped = 0.0;
  for (const double at : {0.004, 0.010, 0.016}) {
    auto first = problem(Integrator::Hybrid, at), second = problem(Integrator::Hybrid, T - at);
    for (int t = 0; t < 4; ++t) {
      const Sample both = sample(rng, *whole, false);
      // constant inputs: the CoM and momentum parts compose exactly (the sole point at the split is the kinematic one, so
      // compare through the reference that does the same)
      Sample mid{stepOf(*first, both), both.u};
      VectorXd single = both.u;
      single.segment<6>(6).setZero();  // the right foot lifts off at `at`
      const VectorXd split = stepOf(*second, Sample{mid.x, single});
      const VectorXd y1 = ref.integrate(both.x, both.u, at, Foot::Fixed);
      const VectorXd y = ref.integrate(y1, single, T - at, Foot::Fixed);
      const auto e = errorOf(*whole, y, split);
      EXPECT_LT(e[0], 1e-11);
      EXPECT_LT(e[1], 1e-5);  // only through the base rotation of the first part, which moves the second part's lever arms
      // one mode for the whole stage: the velocity error is the misplaced impulse
      const VectorXd one = stepOf(*whole, Sample{both.x, at >= 0.5 * T ? both.u : single});
      const double misplaced = at >= 0.5 * T ? T - at : at;
      const double dv = errorOf(*whole, y, one)[0];
      EXPECT_NEAR(dv, misplaced / m * both.u.segment<3>(6).norm(), 1e-9);
      snapped = std::max(snapped, dv);
    }
  }
  std::printf("  [switching] half the weight on the switching foot, up to 10 ms misplaced: CoM velocity error up to %.0f mm/s\n", 1e3 * snapped);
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

// Conditioning of the two linear solves for the base velocity: the hybrid's 3 x 3 locked rotational inertia about the CoM
// against the 6 x 6 centroidal block of the Euler and midpoint steps, over postures spread through the joint ranges.
TEST(CentroidalStep, TheRotationalInertiaIsWellConditioned) {
  const auto& m = robot().model();
  pinocchio::Data d(m);
  std::mt19937 rng(31);
  std::uniform_real_distribution<double> n(0.0, 1.0);
  double c3 = 0.0, c6 = 0.0, lowest = 1e9;
  for (int t = 0; t < 2000; ++t) {
    VectorXd q = pinocchio::neutral(m);
    for (int j = 0; j < 23; ++j) q(7 + j) = robot().limits().q_min(j) + n(rng) * (robot().limits().q_max(j) - robot().limits().q_min(j));
    pinocchio::computeCentroidalMap(m, d, q);
    const Eigen::Matrix3d I = d.Ag.block<3, 3>(3, 3);
    EXPECT_LT((I - I.transpose()).norm(), 1e-10 * I.norm());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(0.5 * (I + I.transpose()));
    lowest = std::min(lowest, es.eigenvalues()(0));
    c3 = std::max(c3, es.eigenvalues()(2) / es.eigenvalues()(0));
    const Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(d.Ag.leftCols<6>());
    c6 = std::max(c6, svd.singularValues()(0) / svd.singularValues()(5));
  }
  std::printf("  [conditioning] 2000 postures: locked inertia about the CoM: condition number up to %.1f, smallest eigenvalue %.2f kg m^2; centroidal 6x6 block up to %.0f\n", c3, lowest, c6);
  EXPECT_GT(lowest, 0.05);
  EXPECT_LT(c3, 100.0);
}
