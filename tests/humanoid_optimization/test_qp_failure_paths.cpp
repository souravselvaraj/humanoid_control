// M1: every failure path of the QP backend is reported, and nothing invalid is accepted.
// Acceptance rule used throughout the project: status == Success AND the independent KKT check passes.
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "support/random_ocp_qp.hpp"

#include <limits>

using namespace hc;

namespace {

test::RandomQpOptions baseOptions() {
  test::RandomQpOptions o;
  o.nx = 6; o.nu = 4; o.N = 15; o.nbx = 3; o.n_general = 2; o.n_wrench = 2; o.n_cone = 3; o.n_equality = 1;
  o.contact_schedule = true; o.segment = 4; o.seed = 4;
  return o;
}

const ocp::KktTolerances kTol{1e-6, 1e-8, 1e-8, 1e-6};

bool accepted(const qp::QpSolveInfo& info, const ocp::OcpQp& qp, const ocp::OcpQpSolution& sol) {
  return info.status == qp::QpStatus::Success && ocp::satisfies(ocp::computeKktResiduals(qp, sol), kTol);
}

}  // namespace

TEST(QpFailurePaths, NominalProblemIsAccepted) {
  ocp::OcpQp qp = test::makeRandomOcpQp(baseOptions());
  qp::HpipmOcpSolver solver(qp.allDims());
  ocp::OcpQpSolution sol(qp.allDims());
  EXPECT_TRUE(accepted(solver.solve(qp, sol, {}), qp, sol));
}

TEST(QpFailurePaths, NonFiniteDataIsRejectedBeforeSolving) {
  for (int which = 0; which < 4; ++which) {
    ocp::OcpQp qp = test::makeRandomOcpQp(baseOptions());
    const double bad = which % 2 == 0 ? std::numeric_limits<double>::quiet_NaN() : std::numeric_limits<double>::infinity();
    if (which == 0) qp.stage(3).A(1, 2) = bad;
    if (which == 1) qp.stage(2).lbu(0) = -bad;  // -inf bound: inactive bounds must use masks, not inf
    if (which == 2) qp.stage(5).q(0) = bad;
    if (which == 3) qp.x0()(0) = bad;
    qp::HpipmOcpSolver solver(qp.allDims());
    ocp::OcpQpSolution sol(qp.allDims());
    EXPECT_EQ(solver.solve(qp, sol, {}).status, qp::QpStatus::InvalidInput) << "case " << which;
  }
}

TEST(QpFailurePaths, InvalidMasksAndCrossedBoundsAreRejected) {
  {
    ocp::OcpQp qp = test::makeRandomOcpQp(baseOptions());
    qp.stage(2).mask_lg(0) = 0.5;
    qp::HpipmOcpSolver solver(qp.allDims());
    ocp::OcpQpSolution sol(qp.allDims());
    EXPECT_EQ(solver.solve(qp, sol, {}).status, qp::QpStatus::InvalidInput);
  }
  {
    ocp::OcpQp qp = test::makeRandomOcpQp(baseOptions());
    qp.stage(1).lbu(1) = qp.stage(1).ubu(1) + 1.0;  // both sides active, lb > ub
    qp::HpipmOcpSolver solver(qp.allDims());
    ocp::OcpQpSolution sol(qp.allDims());
    EXPECT_EQ(solver.solve(qp, sol, {}).status, qp::QpStatus::InvalidInput);
  }
  {  // crossed bounds are allowed when one side is inactive (the inactive value is ignored)
    ocp::OcpQp qp = test::makeRandomOcpQp(baseOptions());
    qp.stage(1).lbu(1) = qp.stage(1).ubu(1) + 1.0;
    qp.stage(1).mask_lbu(1) = 0.0;
    qp::HpipmOcpSolver solver(qp.allDims());
    ocp::OcpQpSolution sol(qp.allDims());
    EXPECT_TRUE(accepted(solver.solve(qp, sol, {}), qp, sol));
  }
}

TEST(QpFailurePaths, DimensionMismatchAndIterationCapAreRejected) {
  ocp::OcpQp qp = test::makeRandomOcpQp(baseOptions());
  qp::HpipmOcpSolver solver(qp.allDims(), qp::HpipmMode::Balance, 30);
  ocp::OcpQpSolution sol(qp.allDims());
  qp::HpipmSettings s;
  s.iter_max = 31;  // above the construction-time cap
  EXPECT_EQ(solver.solve(qp, sol, s).status, qp::QpStatus::InvalidInput);
  qp.stage(4).B.resize(qp.stage(4).B.rows(), qp.stage(4).B.cols() + 1);
  EXPECT_EQ(solver.solve(qp, sol, {}).status, qp::QpStatus::DimensionMismatch);
  EXPECT_NE(qp.validateStructure(), "");
}

TEST(QpFailurePaths, IterationLimitIsReportedAndNotAccepted) {
  ocp::OcpQp qp = test::makeRandomOcpQp(baseOptions());
  qp::HpipmOcpSolver solver(qp.allDims());
  ocp::OcpQpSolution sol(qp.allDims());
  qp::HpipmSettings s;
  s.iter_max = 2;
  const auto info = solver.solve(qp, sol, s);
  EXPECT_EQ(info.status, qp::QpStatus::MaxIterations);
  EXPECT_FALSE(accepted(info, qp, sol));
  EXPECT_FALSE(ocp::satisfies(ocp::computeKktResiduals(qp, sol), kTol));  // the iterate itself is not a solution
}

// An unreachable terminal state box. HPIPM gives no infeasibility certificate; the honest report is
// "not converged" with a large primal residual, never Success.
TEST(QpFailurePaths, InfeasibleProblemIsNotConverged) {
  test::RandomQpOptions o = baseOptions();
  o.infeasible = true;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  qp::HpipmOcpSolver solver(qp.allDims());
  ocp::OcpQpSolution sol(qp.allDims());
  const auto info = solver.solve(qp, sol, {});
  RecordProperty("qp_status", qp::toString(info.status));
  EXPECT_NE(info.status, qp::QpStatus::Success);
  EXPECT_FALSE(accepted(info, qp, sol));
  const auto res = ocp::computeKktResiduals(qp, sol);
  EXPECT_GT(res.maxPrimal(), 1e-3) << "an infeasible problem cannot have a primal-feasible iterate";
}

// The same unreachable row as an exact-L1 soft constraint: feasible, the slack measures the relaxation.
TEST(QpFailurePaths, SoftRelaxationMakesInfeasibleRowFeasibleWithReportedSlack) {
  test::RandomQpOptions o = baseOptions();
  o.infeasible = true;
  ocp::OcpQp hard = test::makeRandomOcpQp(o);
  std::vector<ocp::StageDims> dims = hard.allDims();
  dims.back().ns = 1;
  ocp::OcpQp qp(dims);
  for (int k = 0; k <= o.N; ++k) {
    auto ns = qp.stage(k);
    qp.stage(k) = hard.stage(k);
    qp.stage(k).idxs = ns.idxs; qp.stage(k).Zl = ns.Zl; qp.stage(k).Zu = ns.Zu; qp.stage(k).zl = ns.zl; qp.stage(k).zu = ns.zu;
  }
  qp.x0() = hard.x0();
  auto& last = qp.stage(o.N);
  last.idxs = {0};  // terminal box row x_N[0]: index 0 in [box-u (none) | box-x | general]
  last.zl << 1e3; last.zu << 1e3;  // exact L1 weight
  last.Zl << 1e-6; last.Zu << 1e-6;
  ASSERT_EQ(qp.validateStructure(), "");

  qp::HpipmOcpSolver solver(qp.allDims());
  ocp::OcpQpSolution sol(qp.allDims());
  const auto info = solver.solve(qp, sol, {});
  ASSERT_EQ(info.status, qp::QpStatus::Success) << qp::toString(info.status);
  EXPECT_TRUE(ocp::satisfies(ocp::computeKktResiduals(qp, sol), kTol));
  const double slack = sol.sl[static_cast<std::size_t>(o.N)](0);
  RecordProperty("terminal_slack", std::to_string(slack));
  EXPECT_GT(slack, 100.0);  // the relaxation is large and visible, not hidden
  EXPECT_NEAR(sol.x[static_cast<std::size_t>(o.N)](0) + slack, qp.stage(o.N).lbx(0), 1e-6 * std::max(1.0, slack));
}

TEST(QpFailurePaths, NegativeSoftPenaltyIsRejected) {
  test::RandomQpOptions o = baseOptions();
  ocp::OcpQp hard = test::makeRandomOcpQp(o);
  std::vector<ocp::StageDims> dims = hard.allDims();
  dims[3].ns = 1;
  ocp::OcpQp qp(dims);
  for (int k = 0; k <= o.N; ++k) {
    auto ns = qp.stage(k);
    qp.stage(k) = hard.stage(k);
    qp.stage(k).idxs = ns.idxs; qp.stage(k).Zl = ns.Zl; qp.stage(k).Zu = ns.Zu; qp.stage(k).zl = ns.zl; qp.stage(k).zu = ns.zu;
  }
  qp.x0() = hard.x0();
  qp.stage(3).zl << -1.0;
  qp::HpipmOcpSolver solver(qp.allDims());
  ocp::OcpQpSolution sol(qp.allDims());
  EXPECT_EQ(solver.solve(qp, sol, {}).status, qp::QpStatus::InvalidInput);
}
