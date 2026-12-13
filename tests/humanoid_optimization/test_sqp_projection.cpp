// O1 inside the SQP: QpStrategy::ProjectEqualities must give the same nonlinear solution as the Full
// strategy, with acceptance decided by the same independent check on the full QP. Solutions are also
// verified by single-shooting rollouts (independent of both QP paths).
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "support/malloc_counter.hpp"
#include "support/problems/attitude.hpp"
#include "support/problems/linear_ocp.hpp"
#include "support/problems/pendulum.hpp"
#include "support/random_ocp_qp.hpp"

#include <cmath>
#include <string>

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

std::vector<VectorXd> rolloutStates(const ocp::NonlinearOcp& p, const VectorXd& x_init, const std::vector<VectorXd>& us) {
  std::vector<VectorXd> xs{x_init};
  for (int k = 0; k < p.horizon(); ++k) {
    ocp::StageEvaluation e;
    e.allocate(p.structure(k), p.structure(k + 1).nxq, p.structure(k + 1).ndx);
    p.evaluate(k, xs.back(), us[static_cast<std::size_t>(k)], false, e);
    xs.push_back(e.f);
  }
  return xs;
}

double maxDiff(const std::vector<VectorXd>& a, const std::vector<VectorXd>& b) {
  double m = 0.0;
  for (std::size_t k = 0; k < a.size(); ++k) m = std::max(m, (a[k] - b[k]).lpNorm<Eigen::Infinity>());
  return m;
}

std::string describe(const ocp::SqpResult& r) {
  return std::string(ocp::toString(r.status)) + " after " + std::to_string(r.iterations) + " iterations; stat " +
         std::to_string(r.residuals.stationarity) + " primal " + std::to_string(r.residuals.maxPrimal());
}

struct Both {
  ocp::SqpResult full, proj;
  Trajectory tf, tp;
};

Both solveBoth(const ocp::NonlinearOcp& p, const VectorXd& x_init, const Trajectory& guess, const ocp::SqpSettings& s,
               int qp_cap = 100) {
  Both b{{}, {}, guess, guess};
  ocp::SqpSolver full(p, qp::HpipmMode::Balance, 200, qp_cap, ocp::QpStrategy::Full);
  ocp::SqpSolver proj(p, qp::HpipmMode::Balance, 200, qp_cap, ocp::QpStrategy::ProjectEqualities);
  b.full = full.solve(x_init, b.tf.xs, b.tf.us, s);
  b.proj = proj.solve(x_init, b.tp.xs, b.tp.us, s);
  return b;
}

}  // namespace

// Humanoid-shaped constraint structure with nonlinear dynamics (QP-as-NLP + gamma tanh(Mx)).
TEST(SqpProjection, HumanoidShapedNonlinearProblemMatchesFullStrategy) {
  test::RandomQpOptions o;
  o.nx = 24; o.nu = 24; o.N = 12; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 4; o.seed = 5; o.gamma = 0.3;
  const auto rnd = test::makeRandomOcp(o);
  const test::LinearOcp p(rnd.qp, o.gamma, rnd.M);
  Trajectory guess;
  guess.xs = rnd.x_nominal;
  guess.us = rnd.u_nominal;
  ocp::SqpSettings s;
  s.max_iterations = 50;
  const Both b = solveBoth(p, rnd.qp.x0(), guess, s);
  ASSERT_EQ(b.full.status, ocp::SqpStatus::Converged) << describe(b.full);
  ASSERT_EQ(b.proj.status, ocp::SqpStatus::Converged) << describe(b.proj);
  EXPECT_LE(maxDiff(b.tf.xs, b.tp.xs), 1e-6);
  EXPECT_LE(maxDiff(b.tf.us, b.tp.us), 1e-6);
  EXPECT_LE(maxDiff(rolloutStates(p, rnd.qp.x0(), b.tp.us), b.tp.xs), 1e-7);
  EXPECT_LE(std::abs(b.full.iterations - b.proj.iterations), 1);
  EXPECT_GT(b.proj.timings.qp_project, 0.0);
  RecordProperty("sqp_iterations_full", b.full.iterations);
  RecordProperty("sqp_iterations_projected", b.proj.iterations);
  RecordProperty("ipm_iterations_full", b.full.qp_iterations);
  RecordProperty("ipm_iterations_projected", b.proj.qp_iterations);
}

// Time-varying equality (u = 0 window, a box with lb == ub): eliminated by variable fixing.
TEST(SqpProjection, PassiveWindowIsEnforcedByVariableFixing) {
  test::PendulumOptions o;
  o.passive_begin = 10;
  o.passive_end = 20;
  const test::Pendulum p(o);
  const VectorXd x_init = VectorXd::Zero(2);
  ocp::SqpSettings s;
  s.max_iterations = 150;
  const Both b = solveBoth(p, x_init, constantGuess(p, x_init), s);
  ASSERT_EQ(b.proj.status, ocp::SqpStatus::Converged) << describe(b.proj);
  ASSERT_EQ(b.full.status, ocp::SqpStatus::Converged) << describe(b.full);
  for (int k = o.passive_begin; k < o.passive_end; ++k) EXPECT_LE(std::abs(b.tp.us[static_cast<std::size_t>(k)](0)), 1e-8);
  EXPECT_LE(maxDiff(b.tf.us, b.tp.us), 1e-5);
  EXPECT_LE(maxDiff(rolloutStates(p, x_init, b.tp.us), b.tp.xs), 1e-7);
}

TEST(SqpProjection, InfeasibleTerminalEqualityIsNeverConverged) {
  test::PendulumOptions o;
  o.N = 10;
  o.terminal_equality = true;
  const test::Pendulum p(o);
  const VectorXd x_init = VectorXd::Zero(2);
  ocp::SqpSettings s;
  s.max_iterations = 50;
  ocp::SqpSolver proj(p, qp::HpipmMode::Balance, 200, 100, ocp::QpStrategy::ProjectEqualities);
  Trajectory t = constantGuess(p, x_init);
  const auto r = proj.solve(x_init, t.xs, t.us, s);
  RecordProperty("sqp_status", ocp::toString(r.status));
  EXPECT_NE(r.status, ocp::SqpStatus::Converged) << describe(r);
}

// Soft state constraints (exact-L1 slacks) through the projection: same relaxation as Full.
TEST(SqpProjection, SoftStateConstraintsGiveTheSameRelaxation) {
  test::PendulumOptions o;
  o.N = 40;
  o.soft_state_constraints = true;
  VectorXd x_init(2);
  x_init << M_PI - 0.4, 0.3;
  const test::Pendulum p(o);
  ocp::SqpSettings s;
  s.max_iterations = 100;
  s.qp.iter_max = 200;
  const Both b = solveBoth(p, x_init, constantGuess(p, x_init), s, 200);
  ASSERT_EQ(b.full.status, ocp::SqpStatus::Converged) << describe(b.full);
  ASSERT_EQ(b.proj.status, ocp::SqpStatus::Converged) << describe(b.proj);
  EXPECT_NEAR(b.proj.residuals.max_soft_slack, b.full.residuals.max_soft_slack, 1e-6);
  EXPECT_GT(b.proj.residuals.max_soft_slack, 1e-3);
  EXPECT_LE(maxDiff(b.tf.us, b.tp.us), 1e-5);
}

TEST(SqpProjection, ManifoldProblemWithoutEqualitiesIsUnchanged) {
  const test::Attitude p(test::AttitudeOptions{});
  VectorXd x_init = VectorXd::Zero(7);
  x_init(3) = 1.0;
  ocp::SqpSettings s;
  s.max_iterations = 100;
  const Both b = solveBoth(p, x_init, constantGuess(p, x_init), s);
  ASSERT_EQ(b.proj.status, ocp::SqpStatus::Converged) << describe(b.proj);
  ASSERT_EQ(b.full.status, ocp::SqpStatus::Converged) << describe(b.full);
  EXPECT_EQ(b.full.iterations, b.proj.iterations);
  EXPECT_LE(maxDiff(b.tf.us, b.tp.us), 1e-7);
}

TEST(SqpProjection, WarmStartedResolveIsAllocationFree) {
  test::PendulumOptions o;
  o.N = 40;
  o.passive_begin = 5;
  o.passive_end = 9;
  const test::Pendulum p(o);
  VectorXd x_init(2);
  x_init << M_PI - 0.1, 0.2;
  ocp::SqpSolver sqp(p, qp::HpipmMode::Balance, 200, 100, ocp::QpStrategy::ProjectEqualities);
  Trajectory t = constantGuess(p, x_init);
  ocp::SqpSettings s;
  s.max_iterations = 100;
  ASSERT_EQ(sqp.solve(x_init, t.xs, t.us, s).status, ocp::SqpStatus::Converged);
  const VectorXd x_next = t.xs[1];
  ocp::shiftTrajectory(t.xs, t.us);
  test::startCountingAllocations();
  const auto r = sqp.solve(x_next, t.xs, t.us, s);
  const long allocations = test::stopCountingAllocations();
  EXPECT_EQ(allocations, 0);
  EXPECT_EQ(r.status, ocp::SqpStatus::Converged) << describe(r);
}

// Adaptive real-time iteration: one iteration suffices near the previous solution (stop: Residual or
// Converged); after a large disturbance more iterations are taken (up to the cap); a time budget
// smaller than one iteration stops after min_iterations.
TEST(SqpProjection, AdaptiveBudgetRespondsToResidualAndTime) {
  test::PendulumOptions o;
  o.N = 40;
  const test::Pendulum p(o);
  VectorXd x_init(2);
  x_init << M_PI - 0.1, 0.0;
  ocp::SqpSolver sqp(p, qp::HpipmMode::Balance, 200, 100, ocp::QpStrategy::ProjectEqualities);
  Trajectory t = constantGuess(p, x_init);
  ocp::SqpSettings s;
  s.max_iterations = 100;
  ASSERT_EQ(sqp.solve(x_init, t.xs, t.us, s).status, ocp::SqpStatus::Converged);

  ocp::SqpSettings rti;
  rti.max_iterations = 10;
  rti.rti_primal_threshold = 1e-6;
  rti.rti_stationarity_threshold = 1e-3;
  Trajectory nominal = t;
  ocp::shiftTrajectory(nominal.xs, nominal.us);
  const auto r1 = sqp.solve(t.xs[1], nominal.xs, nominal.us, rti);
  EXPECT_EQ(r1.iterations, 1);
  EXPECT_TRUE(r1.stop == ocp::StopReason::Residual || r1.stop == ocp::StopReason::Converged) << ocp::toString(r1.stop);

  Trajectory kicked = t;
  ocp::shiftTrajectory(kicked.xs, kicked.us);
  VectorXd x_kick = t.xs[1];
  x_kick(1) += 0.5;  // feasible with the hard state constraints (1.5 rad/s makes the first QP infeasible)
  const auto r2 = sqp.solve(x_kick, kicked.xs, kicked.us, rti);
  RecordProperty("iterations_after_kick", r2.iterations);
  ASSERT_NE(r2.stop, ocp::StopReason::Failure) << ocp::toString(r2.status);
  EXPECT_GT(r2.iterations, 1);

  Trajectory timed = t;
  ocp::shiftTrajectory(timed.xs, timed.us);
  ocp::SqpSettings budget = rti;
  budget.time_budget_us = 1.0;  // shorter than any iteration
  const auto r3 = sqp.solve(x_kick, timed.xs, timed.us, budget);
  EXPECT_EQ(r3.iterations, 1);
  EXPECT_EQ(r3.stop, ocp::StopReason::TimeBudget);
}
