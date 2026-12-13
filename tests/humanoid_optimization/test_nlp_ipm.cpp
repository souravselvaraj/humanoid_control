// EXPERIMENTAL O2 (NLP-level primal-dual interior point): must converge to the SAME solution as the
// converged SQP, judged by the SAME NLP KKT residuals, with feasibility measured from h(x,u) and
// trajectories verified by independent rollouts.
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/nlp_ipm_solver.hpp"
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "support/malloc_counter.hpp"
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
  for (std::size_t k = 0; k < a.size(); ++k)
    if (a[k].size() > 0) m = std::max(m, (a[k] - b[k]).lpNorm<Eigen::Infinity>());
  return m;
}

std::string describe(const ocp::IpmResult& r) {
  return std::string(ocp::toString(r.status)) + " after " + std::to_string(r.iterations) + " it, mu " +
         std::to_string(r.mu) + "; stat " + std::to_string(r.residuals.stationarity) + " primal " +
         std::to_string(r.residuals.maxPrimal()) + " comp " + std::to_string(r.residuals.complementarity) +
         " viol " + std::to_string(r.max_violation);
}

}  // namespace

TEST(NlpIpm, ConstrainedQpConvergesToTheQpSolution) {
  test::RandomQpOptions o;
  o.nx = 5; o.nu = 3; o.N = 12; o.nbx = 3; o.n_general = 2; o.n_wrench = 2; o.n_cone = 3; o.n_equality = 1;
  o.contact_schedule = true; o.segment = 3; o.seed = 7;
  const ocp::OcpQp qp = test::makeRandomOcpQp(o);
  qp::HpipmOcpSolver direct(qp.allDims());
  ocp::OcpQpSolution ref(qp.allDims());
  ASSERT_EQ(direct.solve(qp, ref, {}).status, qp::QpStatus::Success);
  const test::LinearOcp problem(qp);
  ocp::NlpIpmSolver ipm(problem);
  Trajectory t = constantGuess(problem, qp.x0());
  ocp::IpmSettings s;
  s.max_iterations = 100;
  s.regularization = 0.0;
  const auto r = ipm.solve(qp.x0(), t.xs, t.us, s);
  ASSERT_EQ(r.status, ocp::IpmStatus::Converged) << describe(r);
  EXPECT_LE(maxDiff(t.xs, ref.x), 1e-5);
  EXPECT_LE(maxDiff(t.us, ref.u), 1e-5);
  EXPECT_LE(r.max_violation, 1e-8);
  EXPECT_EQ(r.qp_iterations, 0);  // every Newton step: one Riccati, no inner IPM iterations
  RecordProperty("ipm_iterations", r.iterations);
}

TEST(NlpIpm, PendulumSwingUpMatchesConvergedSqp) {
  test::PendulumOptions o;
  const test::Pendulum p(o);
  const VectorXd x_init = VectorXd::Zero(2);
  ocp::SqpSolver sqp(p);
  Trajectory ts = constantGuess(p, x_init);
  ocp::SqpSettings ss;
  ss.max_iterations = 150;
  const auto rs = sqp.solve(x_init, ts.xs, ts.us, ss);
  ASSERT_EQ(rs.status, ocp::SqpStatus::Converged);

  ocp::NlpIpmSolver ipm(p);
  Trajectory ti = constantGuess(p, x_init);
  ocp::IpmSettings s;
  s.max_iterations = 200;
  const auto r = ipm.solve(x_init, ti.xs, ti.us, s);
  RecordProperty("ipm_iterations", r.iterations);
  RecordProperty("sqp_iterations", rs.iterations);
  RecordProperty("sqp_qp_iterations", rs.qp_iterations);
  ASSERT_EQ(r.status, ocp::IpmStatus::Converged) << describe(r);
  EXPECT_LE(r.max_violation, 1e-8);
  EXPECT_LE(maxDiff(rolloutStates(p, x_init, ti.us), ti.xs), 1e-7);
  // Swing-up is non-convex: both may reach different local minima from the same guess; report.
  const double du = maxDiff(ti.us, ts.us);
  RecordProperty("max_input_difference_vs_sqp", std::to_string(du));
  if (du > 1e-4) {
    EXPECT_NEAR(r.residuals.cost, rs.residuals.cost, 1e-2 * std::abs(rs.residuals.cost)) << "different local minimum";
  }
}

TEST(NlpIpm, HumanoidShapedNonlinearProblemMatchesSqp) {
  test::RandomQpOptions o;
  o.nx = 24; o.nu = 24; o.N = 12; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 4; o.seed = 5; o.gamma = 0.3;
  const auto rnd = test::makeRandomOcp(o);
  const test::LinearOcp p(rnd.qp, o.gamma, rnd.M);
  ocp::SqpSolver sqp(p, qp::HpipmMode::Balance, 200, 100, ocp::QpStrategy::ProjectEqualities);
  Trajectory ts{rnd.x_nominal, rnd.u_nominal}, ti{rnd.x_nominal, rnd.u_nominal};
  ocp::SqpSettings ss;
  ss.max_iterations = 50;
  const auto rs = sqp.solve(rnd.qp.x0(), ts.xs, ts.us, ss);
  ASSERT_EQ(rs.status, ocp::SqpStatus::Converged);
  ocp::NlpIpmSolver ipm(p);
  ocp::IpmSettings s;
  s.max_iterations = 200;
  const auto r = ipm.solve(rnd.qp.x0(), ti.xs, ti.us, s);
  RecordProperty("ipm_iterations", r.iterations);
  RecordProperty("sqp_iterations", rs.iterations);
  RecordProperty("sqp_qp_iterations", rs.qp_iterations);
  ASSERT_EQ(r.status, ocp::IpmStatus::Converged) << describe(r);
  // Both are converged to stationarity <= 1e-6 (absolute) independently; with the smallest stage-Hessian
  // eigenvalue of this family O(0.1 w^2) ~ 1e-2 the two solutions can differ by ~1e-6 / 1e-2 = 1e-4.
  EXPECT_LE(maxDiff(ti.xs, ts.xs), 1e-4);
  EXPECT_LE(maxDiff(ti.us, ts.us), 1e-4);
  EXPECT_NEAR(r.residuals.cost, rs.residuals.cost, 1e-6 * std::abs(rs.residuals.cost));
  EXPECT_LE(r.max_violation, 1e-8);
}

TEST(NlpIpm, PassiveWindowEqualityIsEnforced) {
  test::PendulumOptions o;
  o.passive_begin = 10;
  o.passive_end = 20;
  const test::Pendulum p(o);
  const VectorXd x_init = VectorXd::Zero(2);
  ocp::NlpIpmSolver ipm(p);
  Trajectory t = constantGuess(p, x_init);
  ocp::IpmSettings s;
  s.max_iterations = 200;
  const auto r = ipm.solve(x_init, t.xs, t.us, s);
  ASSERT_EQ(r.status, ocp::IpmStatus::Converged) << describe(r);
  for (int k = o.passive_begin; k < o.passive_end; ++k) EXPECT_LE(std::abs(t.us[static_cast<std::size_t>(k)](0)), 1e-8);
}

TEST(NlpIpm, InfeasibleTerminalEqualityIsNeverConverged) {
  test::PendulumOptions o;
  o.N = 10;
  o.terminal_equality = true;
  const test::Pendulum p(o);
  const VectorXd x_init = VectorXd::Zero(2);
  ocp::NlpIpmSolver ipm(p);
  Trajectory t = constantGuess(p, x_init);
  ocp::IpmSettings s;
  s.max_iterations = 50;
  const auto r = ipm.solve(x_init, t.xs, t.us, s);
  RecordProperty("ipm_status", ocp::toString(r.status));
  EXPECT_NE(r.status, ocp::IpmStatus::Converged) << describe(r);
}

TEST(NlpIpm, SoftRowsAreRejectedAsUnsupported) {
  test::PendulumOptions o;
  o.soft_state_constraints = true;
  const test::Pendulum p(o);
  const VectorXd x_init = VectorXd::Zero(2);
  ocp::NlpIpmSolver ipm(p);
  Trajectory t = constantGuess(p, x_init);
  EXPECT_EQ(ipm.solve(x_init, t.xs, t.us, ocp::IpmSettings{}).status, ocp::IpmStatus::Unsupported);
}

TEST(NlpIpm, WarmStartedResolveIsAllocationFree) {
  test::PendulumOptions o;
  o.N = 40;
  const test::Pendulum p(o);
  VectorXd x_init(2);
  x_init << M_PI - 0.1, 0.2;
  ocp::NlpIpmSolver ipm(p);
  Trajectory t = constantGuess(p, x_init);
  ocp::IpmSettings s;
  s.max_iterations = 200;
  ASSERT_EQ(ipm.solve(x_init, t.xs, t.us, s).status, ocp::IpmStatus::Converged);
  const VectorXd x_next = t.xs[1];
  ocp::shiftTrajectory(t.xs, t.us);
  ipm.shiftDuals();
  test::startCountingAllocations();
  const auto r = ipm.solve(x_next, t.xs, t.us, s);
  const long allocations = test::stopCountingAllocations();
  EXPECT_EQ(allocations, 0);
  EXPECT_EQ(r.status, ocp::IpmStatus::Converged) << describe(r);
  RecordProperty("warm_ipm_iterations", r.iterations);
}
