// G1 kinematic-centroidal problem (MATHEMATICS.md §9): analytic derivatives against finite differences
// on the manifold, the standing equilibrium, and an O1 solve verified on the original problem.
#include <gtest/gtest.h>

#include "model/robot_model.hpp"
#include "mpc/centroidal_ocp.hpp"
#include "ocp/sqp_solver.hpp"
#include "support/fd_check.hpp"
#include "support/original_problem.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/data.hpp>

#include <memory>
#include <random>

using namespace hc;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using model::Side;

namespace {

const std::string kUrdf = std::string(HC_ROBOTS_DIR) + "/g1_23dof/g1_23dof_rev_1_0.urdf";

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

std::unique_ptr<mpc::CentroidalOcp> standingProblem(int N = 5) {
  mpc::CentroidalSettings s;
  s.N = N;
  auto pp = std::make_unique<mpc::CentroidalOcp>(robot(), s);
  mpc::CentroidalOcp& p = *pp;
  const VectorXd q = robot().standingConfiguration();
  const VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(q);
  p.setStateReference(x);
  p.setInputReference(p.gravityCompensation(x));
  anchorAt(p, q);
  return pp;
}

}  // namespace

TEST(CentroidalOcp, DerivativesMatchFiniteDifferencesOnTheManifold) {
  auto pp = standingProblem(4);
  mpc::CentroidalOcp& p = *pp;
  p.setStance(2, false, true);  // left swing at stage 2 (swing row active)
  p.setSwingReference(2, Side::Left, 0.05, 0.2);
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

