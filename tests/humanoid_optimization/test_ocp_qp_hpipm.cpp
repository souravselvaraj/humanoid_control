// M1: structured QP layer — HPIPM backend validated against analytical and independent references.
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "support/dense_qp.hpp"
#include "support/random_ocp_qp.hpp"

#include <proxsuite/proxqp/dense/dense.hpp>

#include <Eigen/Dense>

#include <cmath>
#include <random>

using namespace hc;
using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace {

// 1e-10 for unconstrained problems (LQR). For problems with lb == ub equality rows the IPM cannot
// reach 1e-10 reliably (both slacks of an equality pair go to zero; measured breakdown in M1,
// D-011), so constrained tests use the solver default 1e-8.
qp::HpipmSettings tightSettings() {
  qp::HpipmSettings s;
  s.tol_stat = s.tol_eq = s.tol_ineq = s.tol_comp = 1e-10;
  s.iter_max = 100;
  return s;
}

qp::HpipmSettings defaultSettings() {
  qp::HpipmSettings s;
  s.iter_max = 100;
  return s;
}

// max_i |a_i - b_i| / (atol + rtol * max(|a_i|, |b_i|)) <= 1
::testing::AssertionResult closeTo(const MatrixXd& a, const MatrixXd& b, double atol, double rtol) {
  if (a.rows() != b.rows() || a.cols() != b.cols()) return ::testing::AssertionFailure() << "size mismatch";
  double worst = 0.0;
  for (Eigen::Index i = 0; i < a.size(); ++i) {
    const double tol = atol + rtol * std::max(std::abs(a.data()[i]), std::abs(b.data()[i]));
    worst = std::max(worst, std::abs(a.data()[i] - b.data()[i]) / tol);
  }
  if (worst <= 1.0) return ::testing::AssertionSuccess();
  return ::testing::AssertionFailure() << "max scaled error " << worst << " (atol " << atol << ", rtol " << rtol << ")";
}

struct ProxResult {
  bool solved = false;
  VectorXd z;
};

ProxResult solveWithProxQp(const test::DenseQp& d) {
  proxsuite::proxqp::dense::QP<double> qp(d.nz, static_cast<int>(d.A.rows()), static_cast<int>(d.C.rows()));
  qp.settings.eps_abs = 1e-12;
  qp.settings.eps_rel = 0.0;
  qp.settings.max_iter = 100000;
  qp.init(d.H, d.g, d.A, d.b, d.C, d.l, d.u);
  qp.solve();
  return {qp.results.info.status == proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED, qp.results.x};
}

// ------------------------------------------------------------------------------------------------
// Unconstrained LQR with cross term S, against the analytical discrete Riccati recursion:
//   K_k = (R + B'P_{k+1}B)^{-1} (S + B'P_{k+1}A),  P_k = Q + A'P_{k+1}A - (S + B'P_{k+1}A)' K_k,
//   u_k = -K_k x_k,  J* = 1/2 x0' P_0 x0,  costate pi_k = P_{k+1} x_{k+1}.
struct Lqr {
  ocp::OcpQp qp;
  std::vector<MatrixXd> K, P;
};

Lqr makeLqr(int nx, int nu, int N, unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd;
  auto randn = [&](int r, int c) { MatrixXd m(r, c); for (int i = 0; i < m.size(); ++i) m.data()[i] = nd(rng); return m; };
  std::vector<ocp::StageDims> dims(static_cast<std::size_t>(N + 1), ocp::StageDims{nx, nu, 0, 0, 0, 0});
  dims.back().nu = 0;
  Lqr lqr{ocp::OcpQp(dims), {}, {}};
  const MatrixXd A = MatrixXd::Identity(nx, nx) + 0.2 / std::sqrt(nx) * randn(nx, nx);  // mildly unstable
  const MatrixXd B = randn(nx, nu) / std::sqrt(nu);
  const MatrixXd M = randn(nx + nu, nx + nu) / std::sqrt(nx + nu);
  const MatrixXd H = M.transpose() * M + 0.5 * MatrixXd::Identity(nx + nu, nx + nu);
  const MatrixXd R = H.topLeftCorner(nu, nu), S = H.topRightCorner(nu, nx), Q = H.bottomRightCorner(nx, nx);
  const MatrixXd QN = 2.0 * Q;
  for (int k = 0; k < N; ++k) {
    auto& s = lqr.qp.stage(k);
    s.A = A; s.B = B; s.Q = Q; s.R = R; s.S = S;
  }
  lqr.qp.stage(N).Q = QN;
  lqr.qp.x0() = randn(nx, 1);

  lqr.P.assign(static_cast<std::size_t>(N + 1), MatrixXd());
  lqr.K.assign(static_cast<std::size_t>(N), MatrixXd());
  lqr.P[static_cast<std::size_t>(N)] = QN;
  for (int k = N - 1; k >= 0; --k) {
    const MatrixXd& Pn = lqr.P[static_cast<std::size_t>(k + 1)];
    const MatrixXd G = S + B.transpose() * Pn * A;
    lqr.K[static_cast<std::size_t>(k)] = (R + B.transpose() * Pn * B).ldlt().solve(G);
    lqr.P[static_cast<std::size_t>(k)] = Q + A.transpose() * Pn * A - G.transpose() * lqr.K[static_cast<std::size_t>(k)];
  }
  return lqr;
}

}  // namespace

TEST(OcpQpHpipm, LqrMatchesAnalyticalRiccati) {
  for (auto [nx, nu, N] : {std::tuple{6, 3, 30}, std::tuple{35, 35, 25}}) {
    SCOPED_TRACE("nx=" + std::to_string(nx) + " nu=" + std::to_string(nu) + " N=" + std::to_string(N));
    Lqr lqr = makeLqr(nx, nu, N, 11);
    qp::HpipmOcpSolver solver(lqr.qp.allDims());
    ocp::OcpQpSolution sol(lqr.qp.allDims());
    qp::HpipmSettings settings = tightSettings();
    settings.reg_prim = 0.0;  // exact comparison: no primal regularization
    const auto info = solver.solve(lqr.qp, sol, settings);
    ASSERT_EQ(info.status, qp::QpStatus::Success) << qp::toString(info.status);

    // Closed-loop rollout of the analytical policy.
    VectorXd x = lqr.qp.x0();
    const double x_scale = std::max(1.0, x.norm());
    for (int k = 0; k < N; ++k) {
      const VectorXd u = -lqr.K[static_cast<std::size_t>(k)] * x;
      EXPECT_TRUE(closeTo(sol.u[static_cast<std::size_t>(k)], u, 1e-9 * x_scale, 1e-8)) << "u at k=" << k;
      EXPECT_TRUE(closeTo(sol.x[static_cast<std::size_t>(k)], x, 1e-9 * x_scale, 1e-8)) << "x at k=" << k;
      x = lqr.qp.stage(k).A * x + lqr.qp.stage(k).B * u;
      // Costate: pi_k = P_{k+1} x_{k+1}  (checks the multiplier sign convention of MATHEMATICS.md §3).
      EXPECT_TRUE(closeTo(sol.pi[static_cast<std::size_t>(k)], lqr.P[static_cast<std::size_t>(k + 1)] * x, 1e-8 * x_scale, 1e-7))
          << "pi at k=" << k;
    }
    const auto res = ocp::computeKktResiduals(lqr.qp, sol);
    const double J_star = 0.5 * lqr.qp.x0().dot(lqr.P[0] * lqr.qp.x0());
    EXPECT_NEAR(res.objective, J_star, 1e-9 * std::max(1.0, std::abs(J_star)));
    EXPECT_LE(res.stationarity, 1e-8 * std::max(1.0, J_star));
    EXPECT_LE(res.dynamics, 1e-10 * x_scale);

    // HPIPM's exported Riccati quantities at stages >= 1: P_k, and K_k with the sign convention
    // u = K x (i.e. HPIPM K = -K_analytical).
    for (int k = 1; k < N; ++k) {
      MatrixXd P, K;
      solver.riccatiCostToGo(k, P);
      solver.riccatiGain(k, K);
      EXPECT_TRUE(closeTo(P, lqr.P[static_cast<std::size_t>(k)], 1e-9, 1e-8)) << "P at k=" << k;
      EXPECT_TRUE(closeTo(K, -lqr.K[static_cast<std::size_t>(k)], 1e-9, 1e-8)) << "K at k=" << k;
    }
  }
}

TEST(OcpQpHpipm, KktCheckerDetectsPerturbations) {
  test::RandomQpOptions o;
  o.nx = 5; o.nu = 3; o.N = 12; o.nbx = 3; o.n_general = 2; o.seed = 3;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  qp::HpipmOcpSolver solver(qp.allDims());
  ocp::OcpQpSolution sol(qp.allDims());
  ASSERT_EQ(solver.solve(qp, sol, defaultSettings()).status, qp::QpStatus::Success);
  const ocp::KktTolerances tol{1e-7, 1e-8, 1e-8, 1e-7};
  ASSERT_TRUE(ocp::satisfies(ocp::computeKktResiduals(qp, sol), tol));

  {  // primal state perturbation -> dynamics residual
    auto bad = sol; bad.x[4](1) += 1e-3;
    EXPECT_GE(ocp::computeKktResiduals(qp, bad).dynamics, 5e-4);
  }
  {  // dynamics multiplier perturbation -> stationarity
    auto bad = sol; bad.pi[2](0) += 1e-3;
    EXPECT_GE(ocp::computeKktResiduals(qp, bad).stationarity, 5e-4);
  }
  {  // input pushed outside its box -> primal violation
    auto bad = sol; bad.u[1](0) = qp.stage(1).ubu(0) + 1e-3;
    EXPECT_GE(ocp::computeKktResiduals(qp, bad).primal, 5e-4);
  }
  {  // negative multiplier on an inequality -> dual infeasibility
    auto bad = sol; bad.lam_lbu[0](0) = -1e-3;
    EXPECT_GE(ocp::computeKktResiduals(qp, bad).dual, 5e-4);
  }
  {  // positive multiplier on a strictly inactive side -> complementarity
    auto bad = sol;
    int k = 1, i = 0;
    for (; k < o.N; ++k) {
      for (i = 0; i < o.nu; ++i) if (sol.u[static_cast<std::size_t>(k)](i) - qp.stage(k).lbu(i) > 1e-2) break;
      if (i < o.nu) break;
    }
    ASSERT_LT(k, o.N) << "no strictly inactive lower bound found";
    bad.lam_lbu[static_cast<std::size_t>(k)](i) = 1.0;
    EXPECT_GE(ocp::computeKktResiduals(qp, bad).complementarity, 1e-2);
  }
}

TEST(OcpQpHpipm, RandomConstrainedQpsAgreeWithProxQp) {
  for (unsigned seed = 1; seed <= 6; ++seed) {
    SCOPED_TRACE("seed " + std::to_string(seed));
    test::RandomQpOptions o;
    o.nx = 5; o.nu = 3; o.N = 12; o.nbx = 3; o.n_general = 2; o.n_wrench = 2; o.n_cone = 3; o.n_equality = 1;
    o.contact_schedule = true; o.segment = 3; o.seed = seed;
    ocp::OcpQp qp = test::makeRandomOcpQp(o);
    ASSERT_EQ(qp.validateStructure(), "");
    qp::HpipmOcpSolver solver(qp.allDims());
    ocp::OcpQpSolution sol(qp.allDims());
    const auto info = solver.solve(qp, sol, defaultSettings());
    ASSERT_EQ(info.status, qp::QpStatus::Success) << qp::toString(info.status);
    const auto res = ocp::computeKktResiduals(qp, sol);
    EXPECT_TRUE(ocp::satisfies(res, {1e-7, 1e-8, 1e-8, 1e-7}))
        << "stat " << res.stationarity << " dyn " << res.dynamics << " eq " << res.equality << " primal " << res.primal
        << " dual " << res.dual << " comp " << res.complementarity;

    const test::DenseQp dense = test::toDense(qp);
    const ProxResult prox = solveWithProxQp(dense);
    ASSERT_TRUE(prox.solved);
    ocp::OcpQpSolution psol(qp.allDims());
    test::fromDense(dense, prox.z, psol);
    for (int k = 0; k <= o.N; ++k) {
      EXPECT_TRUE(closeTo(sol.x[static_cast<std::size_t>(k)], psol.x[static_cast<std::size_t>(k)], 1e-6, 1e-6)) << "x " << k;
      EXPECT_TRUE(closeTo(sol.u[static_cast<std::size_t>(k)], psol.u[static_cast<std::size_t>(k)], 1e-6, 1e-6)) << "u " << k;
    }
    EXPECT_NEAR(res.objective, test::denseObjective(dense, prox.z), 1e-7 * std::max(1.0, std::abs(res.objective)));

    // Non-vacuous: some inequality must be active at the optimum.
    int active = 0;
    for (int k = 0; k < o.N; ++k)
      for (int i = 0; i < o.nu; ++i) {
        const auto& s = qp.stage(k);
        if (s.lbu(i) != s.ubu(i) && (sol.u[static_cast<std::size_t>(k)](i) - s.lbu(i) < 1e-6 || s.ubu(i) - sol.u[static_cast<std::size_t>(k)](i) < 1e-6)) ++active;
      }
    EXPECT_GT(active, 0);
  }
}

TEST(OcpQpHpipm, MaskedRowsAreIgnored) {
  test::RandomQpOptions o;
  o.nx = 6; o.nu = 4; o.N = 12; o.n_wrench = 2; o.n_cone = 3; o.n_equality = 2; o.contact_schedule = true;
  o.segment = 3; o.seed = 5;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  qp::HpipmOcpSolver solver(qp.allDims());
  ocp::OcpQpSolution sol(qp.allDims()), sol2(qp.allDims());
  ASSERT_EQ(solver.solve(qp, sol, defaultSettings()).status, qp::QpStatus::Success);

  // Make every masked row infeasible for the current solution; with masks 0 nothing may change.
  int changed_rows = 0;
  for (int k = 0; k < o.N; ++k) {
    if (test::isStance(o, k)) continue;
    auto& s = qp.stage(k);
    for (int r = 0; r < qp.dims(k).ng; ++r) {
      if (s.mask_lg(r) != 0.0 || s.mask_ug(r) != 0.0) continue;
      const double v = s.C.row(r).dot(sol.x[static_cast<std::size_t>(k)]) + s.D.row(r).dot(sol.u[static_cast<std::size_t>(k)]);
      s.lg(r) = v + 5.0;
      s.ug(r) = v + 6.0;
      ++changed_rows;
    }
  }
  ASSERT_GT(changed_rows, 0);
  ASSERT_EQ(solver.solve(qp, sol2, defaultSettings()).status, qp::QpStatus::Success);
  for (int k = 0; k <= o.N; ++k) {
    EXPECT_TRUE(closeTo(sol2.x[static_cast<std::size_t>(k)], sol.x[static_cast<std::size_t>(k)], 1e-9, 1e-9));
    EXPECT_TRUE(closeTo(sol2.u[static_cast<std::size_t>(k)], sol.u[static_cast<std::size_t>(k)], 1e-9, 1e-9));
  }
}

TEST(OcpQpHpipm, ModeSwitchReusesSolverAndWarmStarts) {
  test::RandomQpOptions o;
  o.nx = 8; o.nu = 6; o.N = 20; o.nbx = 4; o.n_wrench = 4; o.n_cone = 6; o.n_equality = 2;
  o.contact_schedule = true; o.segment = 4; o.seed = 9;
  ocp::OcpQp work = test::makeRandomOcpQp(o);
  qp::HpipmOcpSolver solver(work.allDims());
  ocp::OcpQpSolution sol_a(work.allDims());
  ASSERT_EQ(solver.solve(work, sol_a, defaultSettings()).status, qp::QpStatus::Success);

  // Contact schedule shifted by two stages: new data copied into the same problem object.
  test::RandomQpOptions o2 = o;
  o2.schedule_phase = 2;
  const ocp::OcpQp next = test::makeRandomOcpQp(o2);
  for (int k = 0; k <= o.N; ++k) work.stage(k) = next.stage(k);
  work.x0() = next.x0();

  ocp::OcpQpSolution cold(work.allDims());
  const auto info_cold = solver.solve(work, cold, defaultSettings());
  ASSERT_EQ(info_cold.status, qp::QpStatus::Success);
  for (auto ws : {qp::WarmStart::Primal, qp::WarmStart::PrimalDual}) {
    ocp::OcpQpSolution warm = sol_a;  // previous mode's solution as the guess
    qp::HpipmSettings s = defaultSettings();
    s.warm_start = ws;
    const auto info = solver.solve(work, warm, s);
    ASSERT_EQ(info.status, qp::QpStatus::Success);
    EXPECT_TRUE(ocp::satisfies(ocp::computeKktResiduals(work, warm), {1e-7, 1e-8, 1e-8, 1e-7}));
    for (int k = 0; k <= o.N; ++k) {
      EXPECT_TRUE(closeTo(warm.x[static_cast<std::size_t>(k)], cold.x[static_cast<std::size_t>(k)], 1e-6, 1e-6));
      EXPECT_TRUE(closeTo(warm.u[static_cast<std::size_t>(k)], cold.u[static_cast<std::size_t>(k)], 1e-6, 1e-6));
    }
    RecordProperty(ws == qp::WarmStart::Primal ? "iters_warm_primal" : "iters_warm_primal_dual", info.iterations);
  }
  RecordProperty("iters_cold", info_cold.iterations);
}

// Humanoid-shaped stage structure (M7 preview): nx = nu = 35, boxes, 32 one-sided cone rows on 12
// wrench inputs, 12 stance equality rows, contact schedule.
TEST(OcpQpHpipm, HumanoidShapedEqualityRows) {
  test::RandomQpOptions o;
  o.nx = 35; o.nu = 35; o.N = 10; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 4; o.seed = 21;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  qp::HpipmOcpSolver solver(qp.allDims());
  ocp::OcpQpSolution sol(qp.allDims());
  const auto info = solver.solve(qp, sol, defaultSettings());
  RecordProperty("iterations", info.iterations);
  ASSERT_EQ(info.status, qp::QpStatus::Success) << qp::toString(info.status) << " after " << info.iterations;
  const auto res = ocp::computeKktResiduals(qp, sol);
  EXPECT_TRUE(ocp::satisfies(res, {1e-6, 1e-8, 1e-8, 1e-6}))
      << "stat " << res.stationarity << " dyn " << res.dynamics << " eq " << res.equality << " primal " << res.primal
      << " dual " << res.dual << " comp " << res.complementarity;

  const test::DenseQp dense = test::toDense(qp);
  const ProxResult prox = solveWithProxQp(dense);
  ASSERT_TRUE(prox.solved);
  ocp::OcpQpSolution psol(qp.allDims());
  test::fromDense(dense, prox.z, psol);
  for (int k = 0; k <= o.N; ++k) {
    EXPECT_TRUE(closeTo(sol.x[static_cast<std::size_t>(k)], psol.x[static_cast<std::size_t>(k)], 1e-5, 1e-5)) << "x " << k;
    EXPECT_TRUE(closeTo(sol.u[static_cast<std::size_t>(k)], psol.u[static_cast<std::size_t>(k)], 1e-5, 1e-5)) << "u " << k;
  }
}

// Nearly dependent stage equalities (one row duplicated with 1e-8 noise, consistent right-hand side).
// Measured: HPIPM does not converge in any mode (multipliers diverge; D-012). Required behaviour:
// (1) the failure is reported and never accepted; (2) masking the dependent rows restores
// convergence, and the dropped rows still hold on the solution.
TEST(OcpQpHpipm, NearlyDependentEqualitiesAreDetectedAndCompressed) {
  test::RandomQpOptions o;
  o.nx = 35; o.nu = 35; o.N = 10; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.near_rank_deficient = true; o.contact_schedule = true; o.segment = 4; o.seed = 21;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  qp::HpipmOcpSolver solver(qp.allDims());
  const ocp::KktTolerances tol{1e-6, 1e-8, 1e-8, 1e-6};

  ocp::OcpQpSolution raw(qp.allDims());
  const auto info_raw = solver.solve(qp, raw, defaultSettings());
  RecordProperty("raw_status", qp::toString(info_raw.status));
  // Never a false acceptance: if HPIPM ever reported success, the independent check must agree.
  if (info_raw.status == qp::QpStatus::Success) {
    EXPECT_TRUE(ocp::satisfies(ocp::computeKktResiduals(qp, raw), tol));
  }

  const auto dropped = ocp::maskDependentEqualityRows(qp, 1e-6);
  int stance_stages = 0;
  for (int k = 0; k < o.N; ++k) stance_stages += test::isStance(o, k) ? 1 : 0;
  EXPECT_EQ(static_cast<int>(dropped.size()), stance_stages);  // exactly one dependent row per stance stage

  ocp::OcpQpSolution sol(qp.allDims());
  const auto info = solver.solve(qp, sol, defaultSettings());
  ASSERT_EQ(info.status, qp::QpStatus::Success) << qp::toString(info.status);
  EXPECT_TRUE(ocp::satisfies(ocp::computeKktResiduals(qp, sol), tol));
  for (const auto& d : dropped) EXPECT_LE(ocp::equalityResidual(qp, sol, d), 1e-6);
}
