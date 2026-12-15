// G1 kinematic-centroidal problem (MATHEMATICS.md §9): analytic derivatives against finite differences
// on the manifold, the standing equilibrium, and an O1 solve verified on the original problem.
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include "humanoid_model/robot_model.hpp"
#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "support/fd_check.hpp"
#include "support/original_problem.hpp"

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>

#include <memory>
#include <random>

using namespace hc;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using model::Side;

namespace {

const std::string kUrdf = std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf";

const model::RobotModel& robot() {
  static const model::RobotModel r(kUrdf);
  return r;
}

// Anchors at the current sole poses of configuration q.
void anchorAt(mpc::CentroidalOcp& p, const VectorXd& q) {
  pinocchio::Data d(robot().model());
  pinocchio::framesForwardKinematics(robot().model(), d, q);
  p.setAnchor(Side::Left, d.oMf[robot().soleFrame(Side::Left)]);
  p.setAnchor(Side::Right, d.oMf[robot().soleFrame(Side::Right)]);
}

std::unique_ptr<mpc::CentroidalOcp> standingProblem(int N = 5, bool track_com = false) {
  mpc::CentroidalSettings s;
  s.N = N;
  s.track_com = track_com;
  auto pp = std::make_unique<mpc::CentroidalOcp>(robot(), s);
  mpc::CentroidalOcp& p = *pp;
  const VectorXd q = robot().standingConfiguration();
  const VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(q);
  p.setStateReference(x);
  p.setInputReference(p.gravityCompensation(x));
  if (track_com) {  // off the nominal CoM, so that the CoM residual and its derivatives are exercised
    pinocchio::Data d(robot().model());
    const Eigen::Vector3d c = pinocchio::centerOfMass(robot().model(), d, q);
    for (int k = 0; k <= N; ++k) p.setComReference(k, c + Eigen::Vector3d(0.01, -0.02, 0.005));
  }
  anchorAt(p, q);
  return pp;
}

}  // namespace

class CentroidalOcpCost : public ::testing::TestWithParam<bool> {};  // base or CoM position tracking (D-060)
INSTANTIATE_TEST_SUITE_P(PositionTerm, CentroidalOcpCost, ::testing::Bool(),
                         [](const auto& i) { return std::string(i.param ? "Com" : "Base"); });

TEST_P(CentroidalOcpCost, DerivativesMatchFiniteDifferencesOnTheManifold) {
  auto pp = standingProblem(4, GetParam());
  mpc::CentroidalOcp& p = *pp;
  p.setStance(2, false, true);  // left swing at stage 2 (swing row active)
  {  // general 3D swing target (walking): translated, rotated about two axes, with a 3D velocity
    pinocchio::SE3 T = p.foothold(2, Side::Left);
    T.translation() += Eigen::Vector3d(0.07, -0.02, 0.05);
    T.rotation() = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                   Eigen::AngleAxisd(-0.1, Eigen::Vector3d::UnitY()).toRotationMatrix() * T.rotation();
    p.setSwingTarget(2, Side::Left, T, Eigen::Vector3d(0.3, 0.0, 0.2));
  }
  const VectorXd q0 = robot().standingConfiguration();
  std::mt19937 rng(4);
  std::uniform_real_distribution<double> ud(-1.0, 1.0);
  for (int t = 0; t < 6; ++t) {
    VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(q0);
    for (int i = 0; i < 6; ++i) x(i) = 0.3 * ud(rng);
    VectorXd dq(29);
    for (int i = 0; i < 29; ++i) dq(i) = 0.2 * ud(rng);
    VectorXd tangent = VectorXd::Zero(35);
    tangent.tail(29) = dq;
    VectorXd xp(36);
    p.integrate(0, x, tangent, xp);
    x.tail(30) = xp.tail(30);
    VectorXd u(35);
    for (int i = 0; i < 2; ++i) {
      u.segment<3>(6 * i) << 30.0 * ud(rng), 30.0 * ud(rng), 150.0 + 50.0 * ud(rng);
      u.segment<3>(6 * i + 3) << 5.0 * ud(rng), 5.0 * ud(rng), 2.0 * ud(rng);
    }
    for (int j = 0; j < 23; ++j) u(12 + j) = ud(rng);
    for (int k : {0, 2, 4}) {
      SCOPED_TRACE("sample " + std::to_string(t) + " stage " + std::to_string(k));
      test::checkStage(p, k, x, k < 4 ? u : VectorXd(), 2e-6);
    }
  }
}

// Independent check of the momentum equation (not self-consistent with the model's own formulas):
// Pinocchio's forward dynamics (ABA) with the sole wrenches as external forces and arbitrary joint
// torques and velocities, then the centroidal momentum rate dh_G/dt; it must equal m * hbar_dot of the
// model (gravity, forces, lever arms about the CoM, torques; [lin; ang] ordering, world axes).
TEST(CentroidalOcp, MomentumRateMatchesPinocchioForwardDynamicsWithExternalForces) {
  auto pp = standingProblem(2);
  mpc::CentroidalOcp& p = *pp;
  const pinocchio::Model& m = robot().model();
  pinocchio::Data d(m);
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> ud(-1.0, 1.0);
  for (int t = 0; t < 10; ++t) {
    VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(robot().standingConfiguration());
    VectorXd tangent = VectorXd::Zero(35), xp(36);
    for (int i = 6; i < 35; ++i) tangent(i) = 0.3 * ud(rng);
    p.integrate(0, x, tangent, xp);
    x = xp;
    for (int i = 0; i < 6; ++i) x(i) = 0.5 * ud(rng);
    VectorXd u(35);
    for (int i = 0; i < 35; ++i) u(i) = ud(rng);
    u.segment<3>(0) *= 100.0; u.segment<3>(6) *= 100.0; u.segment<3>(3) *= 10.0; u.segment<3>(9) *= 10.0;
    ocp::StageEvaluation e;
    e.allocate(p.structure(0), 36, 35);
    p.evaluate(0, x, u, false, e);
    const Eigen::Matrix<double, 6, 1> hbar_dot = (e.f.head<6>() - x.head<6>()) / p.settings().dt;

    const VectorXd q = x.tail(30);
    VectorXd v(29), tau = VectorXd::Zero(29);
    for (int i = 0; i < 29; ++i) v(i) = ud(rng);
    for (int i = 6; i < 29; ++i) tau(i) = 20.0 * ud(rng);
    pinocchio::framesForwardKinematics(m, d, q);
    PINOCCHIO_ALIGNED_STD_VECTOR(pinocchio::Force) fext(static_cast<std::size_t>(m.njoints), pinocchio::Force::Zero());
    for (int i = 0; i < 2; ++i) {
      const auto frame = robot().soleFrame(static_cast<Side>(i));
      const Eigen::Vector3d pt = d.oMf[frame].translation();
      const Eigen::Vector3d f = u.segment<3>(6 * i), tq = u.segment<3>(6 * i + 3);
      const pinocchio::Force world(f, tq + pt.cross(f));  // about the world origin, world axes
      const auto j = m.frames[frame].parentJoint;
      fext[j] += d.oMi[j].actInv(world);                  // joint-local (Convention::LOCAL)
    }
    const VectorXd a = pinocchio::aba(m, d, q, v, tau, fext);
    pinocchio::computeCentroidalMomentumTimeVariation(m, d, q, v, a);
    const Eigen::Matrix<double, 6, 1> dhg = d.dhg.toVector() / robot().mass();
    EXPECT_LE((dhg - hbar_dot).lpNorm<Eigen::Infinity>(), 1e-9 * (1.0 + hbar_dot.norm())) << "sample " << t << "\n"
        << dhg.transpose() << "\n" << hbar_dot.transpose();
  }
}

TEST(CentroidalOcp, DifferenceJacobianMatchesFiniteDifferences) {
  auto pp = standingProblem(2);
  mpc::CentroidalOcp& p = *pp;
  const VectorXd x0 = mpc::CentroidalOcp::stateFromConfiguration(robot().standingConfiguration());
  VectorXd t = VectorXd::Constant(35, 0.1), x1(36);
  p.integrate(0, x0, t, x1);
  MatrixXd J(35, 35), Jfd(35, 35);
  p.differenceJacobian(1, x0, x1, J);
  const double eps = 1e-6;
  VectorXd e = VectorXd::Zero(35), xp(36), xm(36), dp(35), dm(35);
  for (int i = 0; i < 35; ++i) {
    e.setZero(); e(i) = eps; p.integrate(1, x1, e, xp);
    e(i) = -eps; p.integrate(1, x1, e, xm);
    p.difference(1, x0, xp, dp);
    p.difference(1, x0, xm, dm);
    Jfd.col(i) = (dp - dm) / (2 * eps);
  }
  EXPECT_LE((J - Jfd).norm() / std::max(1.0, J.norm()), 1e-7);
}

// Gravity compensation at the standing reference is an equilibrium of the model and satisfies every
// constraint row: hbar stays 0, q stays, cone rows strictly feasible, stance rows 0, limits inside.
TEST(CentroidalOcp, StandingReferenceIsAFeasibleEquilibrium) {
  auto pp = standingProblem(3);
  mpc::CentroidalOcp& p = *pp;
  const VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(robot().standingConfiguration());
  const VectorXd u = p.gravityCompensation(x);
  EXPECT_NEAR(u(2) + u(8), robot().mass() * 9.81, 1e-9);
  ocp::StageEvaluation e;
  e.allocate(p.structure(1), 36, 35);
  p.evaluate(1, x, u, true, e);
  VectorXd d(35);
  p.difference(2, x, e.f, d);
  EXPECT_LE(d.lpNorm<Eigen::Infinity>(), 1e-12) << "hbar+ / q+ change at the equilibrium";
  const double cone_max = e.g.segment(mpc::CentroidalOcp::kRowCone, 32).maxCoeff();
  RecordProperty("cone_margin", std::to_string(-cone_max));
  EXPECT_LT(cone_max, -1e-3);  // strictly inside the wrench cone (rows scaled by 1/(m g))
  EXPECT_LE(e.g.segment(mpc::CentroidalOcp::kRowStance, 12).lpNorm<Eigen::Infinity>(), 1e-12);
  EXPECT_TRUE((e.xb.array() > e.lbx.array() + 0.05).all() && (e.xb.array() < e.ubx.array() - 0.05).all());
}

// O1 (SQP + projected HPIPM) recovers from a 0.2 m/s CoM velocity push on the G1 problem; the solution
// is verified on the original problem (defects, equalities, inequalities from h(x,u)).
TEST(CentroidalOcp, SqpConvergesAfterAPushAndIsVerified) {
  auto pp = standingProblem(25);
  mpc::CentroidalOcp& p = *pp;
  const VectorXd xs0 = mpc::CentroidalOcp::stateFromConfiguration(robot().standingConfiguration());
  VectorXd x_init = xs0;
  x_init(0) = 0.2;  // CoM velocity 0.2 m/s along x
  std::vector<VectorXd> xs(26, xs0), us(25, p.gravityCompensation(xs0));
  ocp::SqpSolver sqp(p, qp::HpipmMode::Balance, 200, 100, ocp::QpStrategy::ProjectEqualities);
  ocp::SqpSettings s;
  s.max_iterations = 50;
  const auto r = sqp.solve(x_init, xs, us, s);
  RecordProperty("sqp_iterations", r.iterations);
  RecordProperty("ipm_iterations", r.qp_iterations);
  RecordProperty("time_ms", std::to_string(r.time_total_us * 1e-3));
  ASSERT_EQ(r.status, ocp::SqpStatus::Converged) << ocp::toString(r.status) << " stat " << r.residuals.stationarity
                                                 << " primal " << r.residuals.maxPrimal();
  const test::OriginalReport rep = test::evaluateOriginal(p, x_init, xs, us);
  EXPECT_LE(rep.defect, 1e-8);
  EXPECT_LE(rep.equality, 1e-8);
  EXPECT_LE(rep.inequality, 1e-8);
  EXPECT_LT(std::abs(xs.back()(0)), 0.2);  // the push is being absorbed
}


// Diagnostics (D-047): the cost groups of stageDiagnostics add up to the stage cost evaluate() reports, each group
// responds to its own perturbation, and an input pushed onto a bound is counted as active.
TEST_P(CentroidalOcpCost, StageDiagnosticsDecomposeTheStageCost) {
  auto pp = standingProblem(3, GetParam());
  mpc::CentroidalOcp& p = *pp;
  // A swing stage (stage 1 left foot) with a swing target, so the swing group is exercised too.
  p.setStance(1, false, true);
  p.setSwingReference(1, Side::Left, 0.05, 0.0);
  const VectorXd x0 = mpc::CentroidalOcp::stateFromConfiguration(robot().standingConfiguration());
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0.0, 1.0);
  VectorXd dx(35);
  for (int i = 0; i < 35; ++i) dx(i) = 0.02 * n(rng);
  VectorXd x(36);
  p.integrate(1, x0, dx, x);
  VectorXd u = p.gravityCompensation(x);
  for (int i = 0; i < 35; ++i) u(i) += (i < 12 ? 5.0 : 0.1) * n(rng);
  u.segment<6>(0).setZero();  // swing foot: no wrench
  for (int k = 0; k <= 3; ++k) {
    ocp::StageEvaluation e;
    e.allocate(p.structure(k), 36, 35);
    p.evaluate(k, x, u, false, e);
    const auto d = p.stageDiagnostics(k, x, u);
    double sum = 0.0;
    for (double c : d.cost) {
      EXPECT_GE(c, 0.0);
      sum += c;
    }
    EXPECT_NEAR(sum, e.cost, 1e-9 * (1.0 + e.cost)) << "stage " << k;
    if (k == 1) {
      EXPECT_GT(d.cost[8], 0.0);  // swing pose
    }
    if (k < 3) {
      EXPECT_GT(d.cost[5], 0.0);  // forces off their reference
      EXPECT_GT(d.cost[7], 0.0);  // joint velocities
    }
  }
  // A joint velocity at its URDF bound is an active constraint.
  VectorXd ub = u;
  ub(12) = robot().limits().v_max(0);
  EXPECT_GE(p.stageDiagnostics(2, x, ub).joint_velocity_active, 1);
  EXPECT_EQ(p.stageDiagnostics(2, x, u).joint_velocity_active, 0);
}

// D-060: the LIP input reference in single support puts the stance foot's CoP at the ZMP reference, measured at the foothold
// where the foot stands. The version that takes the sole from the reference configuration puts it there only if the
// configuration's sole is at the foothold: with the nominal posture under a pelvis swayed by s the CoP reference is off by s.
TEST(CentroidalOcp, LipInputReferencePutsTheCopAtTheZmpOfTheRealFoothold) {
  auto pp = standingProblem(2);
  mpc::CentroidalOcp& p = *pp;
  const Eigen::Vector3d zl = p.foothold(0, Side::Left).translation(), zr = p.foothold(0, Side::Right).translation();
  const double sway = 0.08;
  VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(robot().standingConfiguration());
  x(7) += sway;  // the pelvis over the left foot, nominal legs (the MPC's state reference in single support)
  const Eigen::Vector3d acc(0.1, -0.6, 0.0);
  VectorXd u;
  p.referenceInputAtSoles(zl, zr, true, false, acc, zl, u);
  auto copY = [](const VectorXd& w) { return w(3) / w(2); };  // (f, tau) at the sole point, flat sole: p_y = tau_x / f_z
  EXPECT_NEAR(copY(u), 0.0, 1e-12);
  EXPECT_NEAR((u.segment<3>(0) - robot().mass() * (acc + Eigen::Vector3d(0, 0, 9.81))).norm(), 0.0, 1e-9);
  EXPECT_EQ(u.segment<6>(6).norm(), 0.0);
  const VectorXd old = p.referenceInput(x, true, false, acc, zl);
  EXPECT_NEAR(copY(old), -sway, 1e-9);  // asks for a CoP 80 mm inward of the sole (half-width 21 mm)
  // Double support: the total force is F and acts through the ZMP.
  const Eigen::Vector3d zmp = 0.3 * zl + 0.7 * zr;
  p.referenceInputAtSoles(zl, zr, true, true, acc, zmp, u);
  const Eigen::Vector3d F = u.segment<3>(0) + u.segment<3>(6);
  const Eigen::Vector3d M = (zl - zmp).cross(Eigen::Vector3d(u.segment<3>(0))) + u.segment<3>(3) + (zr - zmp).cross(Eigen::Vector3d(u.segment<3>(6))) + u.segment<3>(9);
  EXPECT_LT((F - robot().mass() * (acc + Eigen::Vector3d(0, 0, 9.81))).norm(), 1e-9);
  EXPECT_LT(M.norm(), 1e-9);
}
