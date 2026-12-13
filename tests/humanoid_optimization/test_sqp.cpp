// M1: minimal SQP on manifolds. Solutions are verified independently of the solver's own residuals:
// single-shooting rollouts recompute states, objective and constraints from the returned inputs.
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "support/problems/attitude.hpp"
#include "support/problems/linear_ocp.hpp"
#include "support/problems/pendulum.hpp"
#include "support/random_ocp_qp.hpp"

#include <cmath>

using namespace hc;
using Eigen::VectorXd;

namespace {

struct Trajectory {
  std::vector<VectorXd> xs, us;
};

Trajectory constantGuess(const ocp::NonlinearOcp& p, const VectorXd& x_init) {
  Trajectory t;
  for (int k = 0; k <= p.horizon(); ++k) t.xs.push_back(x_init);
  for (int k = 0; k < p.horizon(); ++k) t.us.push_back(VectorXd::Zero(p.structure(k).nu));
  return t;
}

// Single-shooting rollout of the inputs and its cost (independent of the SQP's multiple-shooting states).
struct Rollout {
  std::vector<VectorXd> xs;
  double cost = 0.0;
};

Rollout rollout(const ocp::NonlinearOcp& p, const VectorXd& x_init, const std::vector<VectorXd>& us) {
  Rollout r;
  r.xs.push_back(x_init);
  for (int k = 0; k <= p.horizon(); ++k) {
    const int nxq1 = k < p.horizon() ? p.structure(k + 1).nxq : 0, ndx1 = k < p.horizon() ? p.structure(k + 1).ndx : 0;
    ocp::StageEvaluation e;
    e.allocate(p.structure(k), nxq1, ndx1);
    const VectorXd u = k < p.horizon() ? us[static_cast<std::size_t>(k)] : VectorXd();
    p.evaluate(k, r.xs.back(), u, false, e);
    r.cost += e.cost;
    if (k < p.horizon()) r.xs.push_back(e.f);
  }
  return r;
}

double maxTangentDistance(const ocp::NonlinearOcp& p, const std::vector<VectorXd>& a, const std::vector<VectorXd>& b) {
  double m = 0.0;
  for (int k = 0; k <= p.horizon(); ++k) {
    VectorXd d(p.structure(k).ndx);
    p.difference(k, a[static_cast<std::size_t>(k)], b[static_cast<std::size_t>(k)], d);
    m = std::max(m, d.lpNorm<Eigen::Infinity>());
  }
  return m;
}

std::string describe(const ocp::SqpResult& r) {
  return std::string(ocp::toString(r.status)) + " after " + std::to_string(r.iterations) + " iterations; stat " +
         std::to_string(r.residuals.stationarity) + " primal " + std::to_string(r.residuals.maxPrimal()) + " comp " +
         std::to_string(r.residuals.complementarity);
}

}  // namespace

TEST(Sqp, LinearProblemConvergesInOneStepToTheQpSolution) {
  test::RandomQpOptions o;
  o.nx = 5; o.nu = 3; o.N = 12; o.nbx = 3; o.n_general = 2; o.n_wrench = 2; o.n_cone = 3; o.n_equality = 1;
  o.contact_schedule = true; o.segment = 3; o.seed = 7;
  const ocp::OcpQp qp = test::makeRandomOcpQp(o);
  qp::HpipmOcpSolver direct(qp.allDims());
  ocp::OcpQpSolution ref(qp.allDims());
  ASSERT_EQ(direct.solve(qp, ref, {}).status, qp::QpStatus::Success);

  const test::LinearOcp problem(qp);
  ocp::SqpSolver sqp(problem);
  Trajectory t = constantGuess(problem, qp.x0());
  ocp::SqpSettings s;
  s.regularization = 0.0;  // exact Newton step on a QP
  const auto r = sqp.solve(qp.x0(), t.xs, t.us, s);
  ASSERT_EQ(r.status, ocp::SqpStatus::Converged) << describe(r);
  EXPECT_EQ(r.iterations, 1);
  EXPECT_DOUBLE_EQ(sqp.iterationLog().front().alpha, 1.0);
  for (int k = 0; k <= o.N; ++k) {
    EXPECT_LE((t.xs[static_cast<std::size_t>(k)] - ref.x[static_cast<std::size_t>(k)]).lpNorm<Eigen::Infinity>(), 1e-7);
    if (k < o.N) {
      EXPECT_LE((t.us[static_cast<std::size_t>(k)] - ref.u[static_cast<std::size_t>(k)]).lpNorm<Eigen::Infinity>(), 1e-7);
    }
  }
}

TEST(Sqp, PendulumSwingUpConvergesAndIsIndependentlyVerified) {
  test::PendulumOptions o;  // N = 60, dt = 0.05 (3 s), u_max = 2 < m g l: requires pumping
  const test::Pendulum p(o);
  ocp::SqpSolver sqp(p);
  const VectorXd x_init = VectorXd::Zero(2);
  Trajectory t = constantGuess(p, x_init);
  ocp::SqpSettings s;
  s.max_iterations = 150;
  const auto r = sqp.solve(x_init, t.xs, t.us, s);
  RecordProperty("sqp_iterations", r.iterations);
  RecordProperty("qp_iterations", r.qp_iterations);
  ASSERT_EQ(r.status, ocp::SqpStatus::Converged) << describe(r);
  // Every accepted iteration solved its QP to an independently checked KKT point.
  for (const auto& it : sqp.iterationLog()) {
    EXPECT_EQ(it.qp.status, qp::QpStatus::Success);
    EXPECT_TRUE(ocp::satisfies(it.qp_kkt, s.qp_acceptance));
  }

  // Independent verification by single shooting.
  const Rollout ro = rollout(p, x_init, t.us);
  EXPECT_LE(maxTangentDistance(p, ro.xs, t.xs), 1e-7) << "multiple-shooting states are not dynamically consistent";
  EXPECT_NEAR(ro.cost, r.residuals.cost, 1e-9 * std::max(1.0, ro.cost));
  int saturated = 0;
  for (int k = 0; k < o.N; ++k) {
    const double u = t.us[static_cast<std::size_t>(k)](0);
    EXPECT_LE(std::abs(u), o.u_max + 1e-8);
    saturated += std::abs(std::abs(u) - o.u_max) < 1e-6 ? 1 : 0;
  }
  for (int k = 1; k <= o.N; ++k) {
    const auto& x = ro.xs[static_cast<std::size_t>(k)];
    EXPECT_LE(std::abs(x(1)), o.omega_max + 1e-8);
    EXPECT_GE(o.l * std::sin(x(0)), -o.wall * o.l - 1e-8);
  }
  EXPECT_GT(saturated, 0) << "torque limit never active: the test does not exercise inequalities";
  // From a zero initial guess this non-convex problem converges to a local optimum that does not
  // reach upright (measured: theta_N = 1.21 rad). That is a property of the problem and the guess,
  // not a solver error; the point is verified above as a KKT point with consistent dynamics.
  RecordProperty("final_theta", std::to_string(t.xs.back()(0)));
}

TEST(Sqp, TimeVaryingEqualityWindowIsEnforced) {
  test::PendulumOptions o;
  o.passive_begin = 10;
  o.passive_end = 20;  // u = 0 (box with lb == ub) only on these stages
  const test::Pendulum p(o);
  ocp::SqpSolver sqp(p);
  const VectorXd x_init = VectorXd::Zero(2);
  Trajectory t = constantGuess(p, x_init);
  ocp::SqpSettings s;
  s.max_iterations = 150;
  const auto r = sqp.solve(x_init, t.xs, t.us, s);
  ASSERT_EQ(r.status, ocp::SqpStatus::Converged) << describe(r);
  for (int k = o.passive_begin; k < o.passive_end; ++k) EXPECT_LE(std::abs(t.us[static_cast<std::size_t>(k)](0)), 1e-8) << k;
  const Rollout ro = rollout(p, x_init, t.us);
  EXPECT_LE(maxTangentDistance(p, ro.xs, t.xs), 1e-7);
}

TEST(Sqp, InfeasibleTerminalConstraintIsNeverReportedAsConverged) {
  test::PendulumOptions o;
  o.N = 10;  // 0.5 s with u_max = 2: the upright terminal equality is unreachable
  o.terminal_equality = true;
  const test::Pendulum p(o);
  ocp::SqpSolver sqp(p);
  const VectorXd x_init = VectorXd::Zero(2);
  Trajectory t = constantGuess(p, x_init);
  ocp::SqpSettings s;
  s.max_iterations = 50;
  const auto r = sqp.solve(x_init, t.xs, t.us, s);
  RecordProperty("sqp_status", ocp::toString(r.status));
  EXPECT_NE(r.status, ocp::SqpStatus::Converged) << describe(r);
  for (const auto& x : t.xs) EXPECT_TRUE(x.allFinite());
}

// From theta = pi - 0.4 the torque limit cannot hold the pendulum (m g l sin 0.4 = 3.8 > 2): the
// first linearized QP with hard state constraints is infeasible. Required behaviour: the hard version
// fails with QpFailure (nothing published); with exact-L1 soft state constraints -- the mechanism
// planned for MPC state constraints -- the SQP converges and reports the relaxation it needed.
TEST(Sqp, SoftStateConstraintsRecoverWhereHardOnesAreInfeasible) {
  test::PendulumOptions o;
  o.N = 40;
  VectorXd x_init(2);
  x_init << M_PI - 0.4, 0.3;
  ocp::SqpSettings s;
  s.max_iterations = 100;
  s.qp.iter_max = 200;  // exact-L1 slacks slow the IPM down (41-66 iterations measured)
  {
    const test::Pendulum p(o);
    ocp::SqpSolver sqp(p, qp::HpipmMode::Balance, 200, 200);
    Trajectory t = constantGuess(p, x_init);
    const auto r = sqp.solve(x_init, t.xs, t.us, s);
    EXPECT_EQ(r.status, ocp::SqpStatus::QpFailure) << describe(r);
  }
  o.soft_state_constraints = true;
  const test::Pendulum p(o);
  ocp::SqpSolver sqp(p, qp::HpipmMode::Balance, 200, 200);
  Trajectory t = constantGuess(p, x_init);
  const auto r = sqp.solve(x_init, t.xs, t.us, s);
  ASSERT_EQ(r.status, ocp::SqpStatus::Converged) << describe(r);
  RecordProperty("max_soft_slack", std::to_string(r.residuals.max_soft_slack));
  EXPECT_GT(r.residuals.max_soft_slack, 1e-3) << "the relaxation must be visible";
  // Independent: the largest wall violation on the rollout equals the reported slack.
  const Rollout ro = rollout(p, x_init, t.us);
  EXPECT_LE(maxTangentDistance(p, ro.xs, t.xs), 1e-7);
  double max_violation = 0.0;
  for (int k = 1; k <= o.N; ++k) {
    const auto& x = ro.xs[static_cast<std::size_t>(k)];
    max_violation = std::max({max_violation, -o.wall * o.l - o.l * std::sin(x(0)), std::abs(x(1)) - o.omega_max});
  }
  EXPECT_NEAR(max_violation, r.residuals.max_soft_slack, 1e-6);
  for (int k = 0; k < o.N; ++k) EXPECT_LE(std::abs(t.us[static_cast<std::size_t>(k)](0)), o.u_max + 1e-8);  // inputs stay hard
}

TEST(Sqp, ShiftedWarmStartConvergesFasterToTheSameSolution) {
  test::PendulumOptions o;
  o.N = 40;
  const test::Pendulum p(o);
  ocp::SqpSolver sqp(p);
  ocp::SqpSettings s;
  s.max_iterations = 100;
  VectorXd x_init(2);
  x_init << M_PI - 0.1, 0.2;  // near upright: holdable with u_max (m g l sin 0.1 = 0.98 < 2)
  Trajectory t = constantGuess(p, x_init);
  ASSERT_EQ(sqp.solve(x_init, t.xs, t.us, s).status, ocp::SqpStatus::Converged);

  const VectorXd x_next = t.xs[1];  // nominal next state
  ocp::shiftTrajectory(t.xs, t.us);
  const auto warm = sqp.solve(x_next, t.xs, t.us, s);
  ASSERT_EQ(warm.status, ocp::SqpStatus::Converged) << describe(warm);

  Trajectory cold_t = constantGuess(p, x_next);
  const auto cold = sqp.solve(x_next, cold_t.xs, cold_t.us, s);
  ASSERT_EQ(cold.status, ocp::SqpStatus::Converged) << describe(cold);
  RecordProperty("iterations_warm", warm.iterations);
  RecordProperty("iterations_cold", cold.iterations);
  EXPECT_LT(warm.iterations, cold.iterations);
  EXPECT_LE(maxTangentDistance(p, t.xs, cold_t.xs), 1e-5);
  for (int k = 0; k < o.N; ++k)
    EXPECT_NEAR(t.us[static_cast<std::size_t>(k)](0), cold_t.us[static_cast<std::size_t>(k)](0), 1e-5);
}

TEST(Sqp, RealTimeIterationReportsIterationLimitWithResiduals) {
  const test::Pendulum p(test::PendulumOptions{});
  ocp::SqpSolver sqp(p);
  const VectorXd x_init = VectorXd::Zero(2);
  Trajectory t = constantGuess(p, x_init);
  ocp::SqpSettings s;
  s.max_iterations = 1;
  const auto r = sqp.solve(x_init, t.xs, t.us, s);
  EXPECT_EQ(r.status, ocp::SqpStatus::IterationLimit);
  EXPECT_EQ(r.iterations, 1);
  EXPECT_TRUE(r.residuals.finite);
  // One iteration from a constant guess is far from optimal: residuals must say so.
  EXPECT_GT(r.residuals.stationarity + r.residuals.maxPrimal(), s.tol_stationarity);
}

TEST(Sqp, FailurePathsAreReported) {
  test::PendulumOptions o;
  o.N = 20;
  const test::Pendulum p(o);
  ocp::SqpSolver sqp(p, qp::HpipmMode::Balance, 30);
  const VectorXd x_init = VectorXd::Zero(2);
  ocp::SqpSettings s;
  {
    Trajectory t = constantGuess(p, x_init);
    t.us.pop_back();
    EXPECT_EQ(sqp.solve(x_init, t.xs, t.us, s).status, ocp::SqpStatus::InvalidInput);
  }
  {
    Trajectory t = constantGuess(p, x_init);
    VectorXd bad = x_init;
    bad(0) = std::nan("");
    EXPECT_EQ(sqp.solve(bad, t.xs, t.us, s).status, ocp::SqpStatus::InvalidInput);
  }
  {
    Trajectory t = constantGuess(p, x_init);
    s.max_iterations = 31;  // above the construction-time cap
    EXPECT_EQ(sqp.solve(x_init, t.xs, t.us, s).status, ocp::SqpStatus::InvalidInput);
    s.max_iterations = 20;
  }
  {
    test::PendulumOptions on = o;
    on.nan_stage = 5;
    const test::Pendulum pn(on);
    ocp::SqpSolver sn(pn);
    Trajectory t = constantGuess(pn, x_init);
    EXPECT_EQ(sn.solve(x_init, t.xs, t.us, s).status, ocp::SqpStatus::EvaluationFailure);
  }
}

TEST(Sqp, AttitudeOnSo3ConvergesWithManifoldConsistentTrajectory) {
  const test::AttitudeOptions o;  // 120 deg rotation about (1,1,0)/sqrt(2), N = 40, dt = 0.05
  const test::Attitude p(o);
  ocp::SqpSolver sqp(p);
  VectorXd x_init = VectorXd::Zero(7);
  x_init(3) = 1.0;  // identity quaternion (x, y, z, w)
  Trajectory t = constantGuess(p, x_init);
  ocp::SqpSettings s;
  s.max_iterations = 100;
  const auto r = sqp.solve(x_init, t.xs, t.us, s);
  RecordProperty("sqp_iterations", r.iterations);
  ASSERT_EQ(r.status, ocp::SqpStatus::Converged) << describe(r);

  const Rollout ro = rollout(p, x_init, t.us);
  EXPECT_LE(maxTangentDistance(p, ro.xs, t.xs), 1e-7);
  EXPECT_NEAR(ro.cost, r.residuals.cost, 1e-9 * std::max(1.0, ro.cost));
  int saturated = 0;
  for (int k = 0; k <= o.N; ++k) {
    EXPECT_NEAR(t.xs[static_cast<std::size_t>(k)].head<4>().norm(), 1.0, 1e-12);
    if (k > 0) {
      EXPECT_LE(t.xs[static_cast<std::size_t>(k)].tail<3>().lpNorm<Eigen::Infinity>(), o.omega_max + 1e-8);
    }
    if (k < o.N) {
      const double m = t.us[static_cast<std::size_t>(k)].lpNorm<Eigen::Infinity>();
      EXPECT_LE(m, o.tau_max + 1e-8);
      saturated += std::abs(m - o.tau_max) < 1e-6 ? 1 : 0;
    }
  }
  EXPECT_GT(saturated, 0) << "torque limit never active";
  const Eigen::Vector3d err = test::so3::Log(o.q_ref.toRotationMatrix().transpose() * test::Attitude::rotation(t.xs.back()));
  RecordProperty("final_attitude_error_rad", std::to_string(err.norm()));
  EXPECT_LT(err.norm(), 0.05);
}
