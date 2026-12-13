// M1: the QP backend and the KKT checker do not allocate after construction, including when the
// contact schedule (masks, equality bounds) changes between solves. Humanoid-sized stage (35/35).
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "humanoid_optimization/qp/projected_hpipm_solver.hpp"
#include "support/malloc_counter.hpp"
#include "support/random_ocp_qp.hpp"

using namespace hc;

TEST(QpAllocation, SolveAndCheckDoNotAllocateAcrossModeSwitches) {
  test::RandomQpOptions o;
  o.nx = 35; o.nu = 35; o.N = 25; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5; o.seed = 2;
  ocp::OcpQp work = test::makeRandomOcpQp(o);
  test::RandomQpOptions o2 = o;
  o2.schedule_phase = 3;
  const ocp::OcpQp next = test::makeRandomOcpQp(o2);

  qp::HpipmOcpSolver solver(work.allDims());
  ocp::OcpQpSolution sol(work.allDims());
  ocp::KktChecker checker(work.allDims());
  qp::HpipmSettings s;
  ASSERT_EQ(solver.solve(work, sol, s).status, qp::QpStatus::Success);  // warm-up outside the count

  // Mode switch: copy same-sized data in place (Eigen reuses storage), warm-started solve, check.
  test::startCountingAllocations();
  for (int k = 0; k <= o.N; ++k) {
    auto& dst = work.stage(k);
    const auto& src = next.stage(k);
    dst.A = src.A; dst.B = src.B; dst.b = src.b; dst.Q = src.Q; dst.S = src.S; dst.R = src.R; dst.q = src.q; dst.r = src.r;
    dst.lbu = src.lbu; dst.ubu = src.ubu; dst.lbx = src.lbx; dst.ubx = src.ubx; dst.C = src.C; dst.D = src.D;
    dst.lg = src.lg; dst.ug = src.ug; dst.mask_lbu = src.mask_lbu; dst.mask_ubu = src.mask_ubu;
    dst.mask_lg = src.mask_lg; dst.mask_ug = src.mask_ug;
  }
  work.x0() = next.x0();
  s.warm_start = qp::WarmStart::PrimalDual;
  const auto info = solver.solve(work, sol, s);
  const auto res = checker.compute(work, sol);
  const long allocations = test::stopCountingAllocations();

  EXPECT_EQ(allocations, 0);
  EXPECT_EQ(info.status, qp::QpStatus::Success);
  EXPECT_TRUE(ocp::satisfies(res, {1e-6, 1e-8, 1e-8, 1e-6}));
}

// O1: the projected solver (projection, in-place HPIPM re-creation for new reduced dimensions, warm
// start mapping, recovery) and the full-QP check do not allocate when the schedule moves.
TEST(QpAllocation, ProjectedSolveDoesNotAllocateWhenReducedDimensionsChange) {
  test::RandomQpOptions o;
  o.nx = 35; o.nu = 35; o.N = 25; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5; o.seed = 2;
  ocp::OcpQp work = test::makeRandomOcpQp(o);
  test::RandomQpOptions o2 = o;
  o2.schedule_phase = 3;
  const ocp::OcpQp next = test::makeRandomOcpQp(o2);

  qp::ProjectedHpipmSolver solver(work.allDims());
  ocp::OcpQpSolution sol(work.allDims());
  ocp::KktChecker checker(work.allDims());
  qp::HpipmSettings s;
  ASSERT_EQ(solver.solve(work, sol, s).status, qp::QpStatus::Success);  // warm-up outside the count

  test::startCountingAllocations();
  for (int k = 0; k <= o.N; ++k) {
    auto& dst = work.stage(k);
    const auto& src = next.stage(k);
    dst.A = src.A; dst.B = src.B; dst.b = src.b; dst.Q = src.Q; dst.S = src.S; dst.R = src.R; dst.q = src.q; dst.r = src.r;
    dst.lbu = src.lbu; dst.ubu = src.ubu; dst.lbx = src.lbx; dst.ubx = src.ubx; dst.C = src.C; dst.D = src.D;
    dst.lg = src.lg; dst.ug = src.ug; dst.mask_lbu = src.mask_lbu; dst.mask_ubu = src.mask_ubu;
    dst.mask_lg = src.mask_lg; dst.mask_ug = src.mask_ug;
  }
  work.x0() = next.x0();
  s.warm_start = qp::WarmStart::Primal;
  const auto info = solver.solve(work, sol, s);
  const auto res = checker.compute(work, sol);
  const long allocations = test::stopCountingAllocations();

  EXPECT_EQ(allocations, 0);
  EXPECT_EQ(info.status, qp::QpStatus::Success);
  EXPECT_TRUE(info.recreated);
  EXPECT_TRUE(ocp::satisfies(res, {1e-6, 1e-8, 1e-8, 1e-6}));
}
