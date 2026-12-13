// Structure-preserving QP scaling (docs/MATHEMATICS.md §7): the scaled solve, mapped back, must satisfy
// the KKT conditions of the ORIGINAL QP in original units and agree with the unscaled solve.
// (Whether scaling helps is a benchmark question: bench_m1_scaling, BENCHMARKS.md.)
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/ocp/qp_scaling.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "humanoid_optimization/qp/projected_hpipm_solver.hpp"
#include "humanoid_optimization/qp/scaled_backend.hpp"
#include "support/malloc_counter.hpp"
#include "support/random_ocp_qp.hpp"

#include <cmath>
#include <memory>
#include <string>

using namespace hc;
using Eigen::MatrixXd;

namespace {

const ocp::KktTolerances kTol{1e-6, 1e-8, 1e-8, 1e-6};

test::RandomQpOptions shaped(unsigned seed) {
  test::RandomQpOptions o;
  o.nx = 24; o.nu = 24; o.N = 10; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 4; o.seed = seed;
  o.state_scale_exp = 1.0;  // states over two decades: non-trivial factors
  return o;
}

double maxRelDiff(const std::vector<Eigen::VectorXd>& a, const std::vector<Eigen::VectorXd>& b) {
  double m = 0.0;
  for (std::size_t k = 0; k < a.size(); ++k)
    if (a[k].size() > 0) m = std::max(m, ((a[k] - b[k]).array().abs() / (1.0 + b[k].array().abs())).maxCoeff());
  return m;
}

std::string describe(const ocp::KktResiduals& r) {
  return "stat " + std::to_string(r.stationarity) + " dyn " + std::to_string(r.dynamics) + " eq " +
         std::to_string(r.equality) + " primal " + std::to_string(r.primal) + " comp " + std::to_string(r.complementarity);
}

}  // namespace

TEST(QpScaling, ScaledSolvesSatisfyTheOriginalKktConditions) {
  for (unsigned seed : {1u, 2u, 3u}) {
    SCOPED_TRACE("seed " + std::to_string(seed));
    const ocp::OcpQp qp = test::makeRandomOcpQp(shaped(seed));
    const auto dims = qp.allDims();
    qp::HpipmOcpSolver ref_solver(dims);
    ocp::OcpQpSolution ref(dims);
    ASSERT_EQ(ref_solver.solve(qp, ref, {}).status, qp::QpStatus::Success);
    for (bool projected : {false, true}) {
      SCOPED_TRACE(projected ? "projected" : "full");
      std::unique_ptr<qp::OcpQpBackend> inner;
      if (projected) inner = std::make_unique<qp::ProjectedHpipmSolver>(dims);
      else inner = std::make_unique<qp::HpipmOcpSolver>(dims);
      qp::ScaledBackend scaled(dims, std::move(inner));
      ocp::OcpQpSolution sol(dims);
      ASSERT_EQ(scaled.solve(qp, sol, {}).status, qp::QpStatus::Success);
      const auto r = ocp::computeKktResiduals(qp, sol);
      EXPECT_TRUE(ocp::satisfies(r, kTol)) << describe(r);
      EXPECT_LE(maxRelDiff(sol.x, ref.x), 1e-5);
      EXPECT_LE(maxRelDiff(sol.u, ref.u), 1e-5);
      const auto& si = scaled.lastScaling();
      EXPECT_TRUE(si.max_variable_factor > 1.5 || si.min_variable_factor < 0.66);  // non-trivial scaling
    }
  }
}

TEST(QpScaling, SoftRowsAreScaledAndRecovered) {
  const ocp::OcpQp qp = test::withSoftRows(test::makeRandomOcpQp(shaped(4)));
  const auto dims = qp.allDims();
  // Reference: the unscaled projected solve (the full-QP path does not converge on this problem within
  // 100 iterations -- lb == ub pairs with exact-L1 slacks and state scaling; D-011/D-017).
  qp::ProjectedHpipmSolver ref_solver(dims);
  ocp::OcpQpSolution ref(dims), sol(dims);
  qp::HpipmSettings hs;
  hs.iter_max = 100;  // exact-L1 slacks need more IPM iterations (41-66 measured on the pendulum)
  ASSERT_EQ(ref_solver.solve(qp, ref, hs).status, qp::QpStatus::Success);
  ASSERT_TRUE(ocp::satisfies(ocp::computeKktResiduals(qp, ref), kTol));
  qp::ScaledBackend scaled(dims, std::make_unique<qp::ProjectedHpipmSolver>(dims));
  ASSERT_EQ(scaled.solve(qp, sol, hs).status, qp::QpStatus::Success);
  const auto r = ocp::computeKktResiduals(qp, sol);
  EXPECT_TRUE(ocp::satisfies(r, kTol)) << describe(r);
  EXPECT_LE(maxRelDiff(sol.sl, ref.sl), 1e-5);
  EXPECT_LE(maxRelDiff(sol.su, ref.su), 1e-5);
}

// With all factors forced to 1 (no Ruiz iterations, no cost factor) the scaled QP is the original QP.
TEST(QpScaling, IdentityScalingReproducesTheQp) {
  const ocp::OcpQp qp = test::makeRandomOcpQp(shaped(5));
  ocp::QpScaling sc(qp.allDims());
  ocp::ScalingSettings st;
  st.iterations = 0;
  st.cost_scaling = false;
  const auto info = sc.compute(qp, st);
  EXPECT_EQ(info.cost_factor, 1.0);
  for (int k = 0; k <= qp.horizon(); ++k) {
    EXPECT_EQ(sc.scaled().stage(k).R, qp.stage(k).R);
    EXPECT_EQ(sc.scaled().stage(k).lbu, qp.stage(k).lbu);
    EXPECT_EQ(sc.scaled().stage(k).lg, qp.stage(k).lg);
  }
}

TEST(QpScaling, ScaledProjectedSolveIsAllocationFree) {
  const ocp::OcpQp qp = test::makeRandomOcpQp(shaped(6));
  const auto dims = qp.allDims();
  qp::ScaledBackend scaled(dims, std::make_unique<qp::ProjectedHpipmSolver>(dims));
  ocp::OcpQpSolution sol(dims);
  qp::HpipmSettings s;
  ASSERT_EQ(scaled.solve(qp, sol, s).status, qp::QpStatus::Success);
  s.warm_start = qp::WarmStart::Primal;
  test::startCountingAllocations();
  const auto info = scaled.solve(qp, sol, s);
  const long allocations = test::stopCountingAllocations();
  EXPECT_EQ(allocations, 0);
  EXPECT_EQ(info.status, qp::QpStatus::Success);
}
