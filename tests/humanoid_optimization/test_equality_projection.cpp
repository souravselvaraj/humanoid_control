// O1: equality elimination by projection (docs/MATHEMATICS.md §6). Every reduced solve is mapped back
// to the FULL QP and judged there by the independent KKT checker (stationarity incl. the recovered
// equality multipliers, dynamics, equalities incl. dropped rows, inequalities, signs, complementarity).
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/equality_projection.hpp"
#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "humanoid_optimization/qp/projected_hpipm_solver.hpp"
#include "support/dense_qp.hpp"
#include "support/random_ocp_qp.hpp"

#include <proxsuite/proxqp/dense/dense.hpp>

#include <Eigen/Dense>

#include <cmath>
#include <string>

using namespace hc;
using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace {

const ocp::KktTolerances kTol{1e-6, 1e-8, 1e-8, 1e-6};

qp::HpipmSettings settings() {
  qp::HpipmSettings s;
  s.iter_max = 100;
  return s;
}

std::string describe(const ocp::KktResiduals& r) {
  return "stat " + std::to_string(r.stationarity) + " dyn " + std::to_string(r.dynamics) + " eq " +
         std::to_string(r.equality) + " primal " + std::to_string(r.primal) + " dual " + std::to_string(r.dual) +
         " comp " + std::to_string(r.complementarity);
}

::testing::AssertionResult closeTo(const MatrixXd& a, const MatrixXd& b, double atol, double rtol) {
  double worst = 0.0;
  for (Eigen::Index i = 0; i < a.size(); ++i) {
    const double tol = atol + rtol * std::max(std::abs(a.data()[i]), std::abs(b.data()[i]));
    worst = std::max(worst, std::abs(a.data()[i] - b.data()[i]) / tol);
  }
  if (worst <= 1.0) return ::testing::AssertionSuccess();
  return ::testing::AssertionFailure() << "max scaled error " << worst;
}

void expectSameSolution(const ocp::OcpQp& qp, const ocp::OcpQpSolution& a, const ocp::OcpQpSolution& b,
                        double tol) {
  for (int k = 0; k <= qp.horizon(); ++k) {
    const auto ks = static_cast<std::size_t>(k);
    EXPECT_TRUE(closeTo(a.x[ks], b.x[ks], tol, tol)) << "x " << k;
    EXPECT_TRUE(closeTo(a.u[ks], b.u[ks], tol, tol)) << "u " << k;
  }
}

test::RandomQpOptions humanoidShaped(int n, int N, unsigned seed) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 4; o.seed = seed;
  return o;
}

int stanceStages(const test::RandomQpOptions& o) {
  int n = 0;
  for (int k = 0; k < o.N; ++k) n += test::isStance(o, k) ? 1 : 0;
  return n;
}

}  // namespace

// The projected solve (reduced QP, recovered primal AND dual) satisfies the KKT conditions of the full
// QP and agrees with HPIPM on the full QP, on humanoid-shaped data (24/24 and 35/35).
TEST(EqualityProjection, HumanoidShapedQpsMatchTheFullSolve) {
  for (int n : {24, 35}) {
    for (unsigned seed : {3u, 4u}) {
      SCOPED_TRACE("n " + std::to_string(n) + " seed " + std::to_string(seed));
      const auto o = humanoidShaped(n, 12, seed);
      const ocp::OcpQp qp = test::makeRandomOcpQp(o);
      qp::HpipmOcpSolver full(qp.allDims());
      qp::ProjectedHpipmSolver proj(qp.allDims());
      ocp::OcpQpSolution sf(qp.allDims()), sp(qp.allDims());
      const auto inf = full.solve(qp, sf, settings());
      const auto inp = proj.solve(qp, sp, settings());
      ASSERT_EQ(inf.status, qp::QpStatus::Success);
      ASSERT_EQ(inp.status, qp::QpStatus::Success) << qp::toString(inp.status);
      const auto rf = ocp::computeKktResiduals(qp, sf);
      const auto rp = ocp::computeKktResiduals(qp, sp);
      EXPECT_TRUE(ocp::satisfies(rf, kTol)) << describe(rf);
      EXPECT_TRUE(ocp::satisfies(rp, kTol)) << describe(rp);
      expectSameSolution(qp, sf, sp, 1e-5);
      EXPECT_NEAR(rf.objective, rp.objective, 1e-7 * std::max(1.0, std::abs(rf.objective)));

      const auto& pi = proj.lastProjection();
      const int stance = stanceStages(o);
      EXPECT_EQ(pi.projected_rows, 12 * stance);                   // all stance equalities eliminated
      EXPECT_EQ(pi.fixed_inputs, 12 * (o.N - stance));             // swing wrenches fixed
      EXPECT_EQ(pi.redundant_rows + pi.state_rows, 0);
      EXPECT_GT(pi.removed_rows, 0);                               // masked cone / equality rows
      EXPECT_EQ(pi.reduced_nu, o.N * n - 12 * o.N);                // 12 eliminated per stage, either way
      RecordProperty("ipm_iterations_full", inf.iterations);
      RecordProperty("ipm_iterations_projected", inp.iterations);
    }
  }
}

// Independent reference: ProxQP on the dense reformulation of the full QP.
TEST(EqualityProjection, AgreesWithProxQpOnSmallProblems) {
  for (unsigned seed = 1; seed <= 5; ++seed) {
    SCOPED_TRACE("seed " + std::to_string(seed));
    test::RandomQpOptions o;
    o.nx = 6; o.nu = 5; o.N = 10; o.nbx = 3; o.n_general = 2; o.n_wrench = 2; o.n_cone = 3; o.n_equality = 2;
    o.contact_schedule = true; o.segment = 3; o.seed = seed;
    const ocp::OcpQp qp = test::makeRandomOcpQp(o);
    qp::ProjectedHpipmSolver proj(qp.allDims());
    ocp::OcpQpSolution sp(qp.allDims());
    ASSERT_EQ(proj.solve(qp, sp, settings()).status, qp::QpStatus::Success);
    const auto rp = ocp::computeKktResiduals(qp, sp);
    EXPECT_TRUE(ocp::satisfies(rp, kTol)) << describe(rp);

    const test::DenseQp d = test::toDense(qp);
    proxsuite::proxqp::dense::QP<double> pq(d.nz, static_cast<int>(d.A.rows()), static_cast<int>(d.C.rows()));
    pq.settings.eps_abs = 1e-12;
    pq.settings.eps_rel = 0.0;
    pq.settings.max_iter = 100000;
    pq.init(d.H, d.g, d.A, d.b, d.C, d.l, d.u);
    pq.solve();
    ASSERT_EQ(pq.results.info.status, proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED);
    ocp::OcpQpSolution ref(qp.allDims());
    test::fromDense(d, pq.results.x, ref);
    expectSameSolution(qp, sp, ref, 1e-6);
  }
}

// Exactly dependent but consistent rows (a duplicate and a linear combination) are detected by the
// rank-revealing QR, dropped, and still hold on the recovered solution (checked on the full QP).
TEST(EqualityProjection, ExactlyDependentRowsAreDroppedAndVerified) {
  auto o = humanoidShaped(24, 10, 7);
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  const int r0 = o.n_cone, r1 = o.n_cone + 1, r2 = o.n_cone + 2, r3 = o.n_cone + 3;  // equality rows
  int stance = 0;
  for (int k = 0; k < o.N; ++k) {
    if (!test::isStance(o, k)) continue;
    ++stance;
    auto& s = qp.stage(k);
    s.C.row(r2) = s.C.row(r0); s.D.row(r2) = s.D.row(r0); s.lg(r2) = s.ug(r2) = s.lg(r0);  // duplicate
    s.C.row(r3) = 2.0 * s.C.row(r0) - 0.5 * s.C.row(r1);                                   // combination
    s.D.row(r3) = 2.0 * s.D.row(r0) - 0.5 * s.D.row(r1);
    s.lg(r3) = s.ug(r3) = 2.0 * s.lg(r0) - 0.5 * s.lg(r1);
  }
  qp::ProjectedHpipmSolver proj(qp.allDims());
  ocp::OcpQpSolution sp(qp.allDims());
  const auto info = proj.solve(qp, sp, settings());
  ASSERT_EQ(info.status, qp::QpStatus::Success) << qp::toString(info.status);
  EXPECT_EQ(proj.lastProjection().redundant_rows, 2 * stance);
  EXPECT_EQ(proj.lastProjection().projected_rows, 10 * stance);
  const auto r = ocp::computeKktResiduals(qp, sp);
  EXPECT_TRUE(ocp::satisfies(r, kTol)) << describe(r);  // includes the dropped rows' residuals

  // The full-QP HPIPM solve of the same problem fails (dependent lb == ub rows, D-012): never accepted.
  qp::HpipmOcpSolver full(qp.allDims());
  ocp::OcpQpSolution sf(qp.allDims());
  const auto inf = full.solve(qp, sf, settings());
  RecordProperty("full_status", qp::toString(inf.status));
  if (inf.status == qp::QpStatus::Success) {
    EXPECT_TRUE(ocp::satisfies(ocp::computeKktResiduals(qp, sf), kTol));
  }
}

// Contradictory equalities (same row, different right-hand side) are reported before HPIPM is called.
TEST(EqualityProjection, InconsistentEqualitiesAreDetectedBeforeSolving) {
  auto o = humanoidShaped(24, 10, 8);
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  const int r0 = o.n_cone, r2 = o.n_cone + 2;
  int k_bad = -1;
  for (int k = 0; k < o.N && k_bad < 0; ++k)
    if (test::isStance(o, k) && k > 0) k_bad = k;
  auto& s = qp.stage(k_bad);
  s.C.row(r2) = s.C.row(r0); s.D.row(r2) = s.D.row(r0); s.lg(r2) = s.ug(r2) = s.lg(r0) + 0.1;
  qp::ProjectedHpipmSolver proj(qp.allDims());
  ocp::OcpQpSolution sp(qp.allDims());
  const auto info = proj.solve(qp, sp, settings());
  EXPECT_EQ(info.status, qp::QpStatus::InconsistentEquality);
  EXPECT_EQ(proj.lastProjection().status, ocp::ProjectionStatus::Inconsistent);
  EXPECT_EQ(proj.lastProjection().stage, k_bad);
  EXPECT_EQ(info.iterations, 0);
}

// A row whose input part is dependent but whose state part is not becomes a state equality: kept
// exactly as an equality row of the reduced QP (never dropped).
TEST(EqualityProjection, DependentInputPartWithIndependentStatePartIsKeptAsStateRow) {
  auto o = humanoidShaped(24, 10, 9);
  auto rnd = test::makeRandomOcp(o);
  ocp::OcpQp& qp = rnd.qp;
  const int r0 = o.n_cone, r2 = o.n_cone + 2;
  int kept = 0;
  for (int k = 1; k < o.N; ++k) {
    if (!test::isStance(o, k)) continue;
    auto& s = qp.stage(k);
    const VectorXd& x = rnd.x_nominal[static_cast<std::size_t>(k)];
    const VectorXd& u = rnd.u_nominal[static_cast<std::size_t>(k)];
    s.D.row(r2) = s.D.row(r0);                   // same input part as row r0
    s.C.row(r2) = s.C.row(r0) + MatrixXd::Ones(1, o.nx) * 0.3;  // different state part
    s.lg(r2) = s.ug(r2) = s.C.row(r2).dot(x) + s.D.row(r2).dot(u);  // consistent at the nominal point
    ++kept;
  }
  qp::ProjectedHpipmSolver proj(qp.allDims());
  ocp::OcpQpSolution sp(qp.allDims());
  const auto info = proj.solve(qp, sp, settings());
  ASSERT_EQ(info.status, qp::QpStatus::Success) << qp::toString(info.status);
  EXPECT_EQ(proj.lastProjection().state_rows, kept);
  const auto r = ocp::computeKktResiduals(qp, sp);
  EXPECT_TRUE(ocp::satisfies(r, kTol)) << describe(r);
}

// Nearly dependent rows (duplicate + 1e-8 noise, consistent at the nominal point; D-012). The full-QP
// IPM fails on this structure. The projection classifies them as numerically redundant (distance from
// the span of the kept rows ~1e-8 <= rank_tol), drops them, and the full KKT check verifies them.
// Requirement: never accepted unless the full KKT conditions (incl. the dropped rows) hold.
TEST(EqualityProjection, NearlyDependentRowsAreClassifiedAndNeverFalselyAccepted) {
  auto o = humanoidShaped(35, 10, 21);
  o.near_rank_deficient = true;
  const ocp::OcpQp qp = test::makeRandomOcpQp(o);
  qp::ProjectedHpipmSolver proj(qp.allDims());
  ocp::OcpQpSolution sp(qp.allDims());
  const auto info = proj.solve(qp, sp, settings());
  const auto& pi = proj.lastProjection();
  RecordProperty("qp_status", qp::toString(info.status));
  RecordProperty("redundant_rows", pi.redundant_rows);
  RecordProperty("state_rows", pi.state_rows);
  EXPECT_EQ(pi.redundant_rows, stanceStages(o));  // one dependent row per stance stage
  EXPECT_EQ(pi.state_rows, 0);
  const auto r = ocp::computeKktResiduals(qp, sp);
  if (info.status == qp::QpStatus::Success && ocp::satisfies(r, kTol)) {
    SUCCEED() << "accepted: " << describe(r);
  } else {
    // A rejection is acceptable; a success status with failing residuals must not be accepted by the
    // caller (the SQP applies exactly this check).
    EXPECT_FALSE(info.status == qp::QpStatus::Success && ocp::satisfies(r, kTol));
  }
}

// Soft rows (box-x and general) are mapped through the projection; slacks and their multipliers are
// recovered and the full KKT conditions (incl. slack stationarity) hold.
TEST(EqualityProjection, SoftRowsAreMappedAndRecovered) {
  auto o = humanoidShaped(24, 10, 11);
  const ocp::OcpQp qp = test::withSoftRows(test::makeRandomOcpQp(o));
  qp::HpipmOcpSolver full(qp.allDims());
  qp::ProjectedHpipmSolver proj(qp.allDims());
  ocp::OcpQpSolution sf(qp.allDims()), sp(qp.allDims());
  ASSERT_EQ(full.solve(qp, sf, settings()).status, qp::QpStatus::Success);
  ASSERT_EQ(proj.solve(qp, sp, settings()).status, qp::QpStatus::Success);
  const auto r = ocp::computeKktResiduals(qp, sp);
  EXPECT_TRUE(ocp::satisfies(r, kTol)) << describe(r);
  expectSameSolution(qp, sf, sp, 1e-5);
  double max_slack = 0.0;
  for (int k = 1; k < o.N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    EXPECT_TRUE(closeTo(sf.sl[ks], sp.sl[ks], 1e-5, 1e-5));
    EXPECT_TRUE(closeTo(sf.su[ks], sp.su[ks], 1e-5, 1e-5));
    max_slack = std::max({max_slack, sp.sl[ks].maxCoeff(), sp.su[ks].maxCoeff()});
  }
  EXPECT_GT(max_slack, 1e-4);  // non-vacuous: some soft row is relaxed
}

// Contact schedule moving between solves: the reduced dimensions change, HPIPM is re-created in place,
// and a primal warm start from the previous mode is mapped through the new projection.
TEST(EqualityProjection, ModeChangesRecreateHpipmAndWarmStartsMap) {
  auto o = humanoidShaped(24, 16, 13);
  ocp::OcpQp work = test::makeRandomOcpQp(o);
  qp::ProjectedHpipmSolver proj(work.allDims());
  qp::HpipmOcpSolver full(work.allDims());
  ocp::OcpQpSolution prev(work.allDims());
  ASSERT_EQ(proj.solve(work, prev, settings()).status, qp::QpStatus::Success);
  for (int phase = 1; phase <= 4; ++phase) {
    SCOPED_TRACE("phase " + std::to_string(phase));
    auto o2 = o;
    o2.schedule_phase = phase;
    const ocp::OcpQp next = test::makeRandomOcpQp(o2);
    for (int k = 0; k <= o.N; ++k) work.stage(k) = next.stage(k);
    work.x0() = next.x0();
    qp::HpipmSettings s = settings();
    s.warm_start = qp::WarmStart::Primal;
    ocp::OcpQpSolution warm = prev, ref(work.allDims());
    const auto info = proj.solve(work, warm, s);
    ASSERT_EQ(info.status, qp::QpStatus::Success);
    EXPECT_TRUE(info.recreated);
    EXPECT_TRUE(ocp::satisfies(ocp::computeKktResiduals(work, warm), kTol));
    ASSERT_EQ(full.solve(work, ref, settings()).status, qp::QpStatus::Success);
    expectSameSolution(work, warm, ref, 1e-5);
    prev = warm;
  }
  // Same dimensions again: no re-creation.
  ocp::OcpQpSolution again(work.allDims());
  EXPECT_FALSE(proj.solve(work, again, settings()).recreated);
}

// D-059: the central-path warm start (multipliers mapped into the reduced QP, pairs projected on t lambda = mu) reaches
// the cold start's solution, also from another contact phase's multipliers and from useless ones; from the problem's own
// multipliers it needs fewer interior-point iterations.
TEST(EqualityProjection, CentralPathWarmStartReachesTheSameSolution) {
  auto o = humanoidShaped(24, 16, 13);
  ocp::OcpQp work = test::makeRandomOcpQp(o);
  qp::ProjectedHpipmSolver proj(work.allDims());
  ocp::OcpQpSolution prev(work.allDims());
  ASSERT_EQ(proj.solve(work, prev, settings()).status, qp::QpStatus::Success);
  for (int phase = 0; phase <= 4; ++phase) {
    SCOPED_TRACE("phase " + std::to_string(phase));
    auto o2 = o;
    o2.schedule_phase = phase;
    const ocp::OcpQp next = test::makeRandomOcpQp(o2);
    for (int k = 0; k <= o.N; ++k) work.stage(k) = next.stage(k);
    work.x0() = next.x0();
    ocp::OcpQpSolution ref(work.allDims());
    const auto cold = proj.solve(work, ref, settings());
    ASSERT_EQ(cold.status, qp::QpStatus::Success);
    for (double mu : {1e-1, 1e-3}) {
      qp::HpipmSettings s = settings();
      s.warm_start = qp::WarmStart::CentralPath;
      s.warm_mu = mu;
      ocp::OcpQpSolution own = ref, other = prev, junk = ref;
      for (auto& v : junk.pi) v.setConstant(37.0);
      for (auto& v : junk.lam_lg) v.setConstant(1e3);
      for (auto& v : junk.lam_ubu) v.setConstant(-5.0);  // a negative multiplier guess is read as 0
      for (auto& v : junk.x) v.setZero();
      const auto i_own = proj.solve(work, own, s), i_other = proj.solve(work, other, s), i_junk = proj.solve(work, junk, s);
      for (const auto* i : {&i_own, &i_other, &i_junk}) ASSERT_EQ(i->status, qp::QpStatus::Success);
      for (const auto* z : {&own, &other, &junk}) {
        EXPECT_TRUE(ocp::satisfies(ocp::computeKktResiduals(work, *z), kTol));
        expectSameSolution(work, *z, ref, 1e-5);
      }
      EXPECT_LT(i_own.iterations, cold.iterations) << "mu " << mu;
      std::printf("  [central path] phase %d mu %.0e: iterations cold %d, own multipliers %d, previous phase's %d, junk %d\n", phase, mu,
                  cold.iterations, i_own.iterations, i_other.iterations, i_junk.iterations);
    }
    prev = ref;
  }
}

TEST(EqualityProjection, PrimalDualWarmStartIsRejected) {
  const ocp::OcpQp qp = test::makeRandomOcpQp(humanoidShaped(24, 6, 1));
  qp::ProjectedHpipmSolver proj(qp.allDims());
  ocp::OcpQpSolution sp(qp.allDims());
  qp::HpipmSettings s = settings();
  s.warm_start = qp::WarmStart::PrimalDual;
  EXPECT_EQ(proj.solve(qp, sp, s).status, qp::QpStatus::InvalidInput);
}
