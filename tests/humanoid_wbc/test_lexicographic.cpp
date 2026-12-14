// Strict-priority weighted least squares (MATHEMATICS §11), checked against analytic cases and an
// INDEPENDENT reference cascade: ProxQP on z with every higher level kept by EXPLICIT equality
// constraints B_j z = B_j z_j* (no null space, no QR; redundant equalities allowed in ProxQP).
#include "humanoid_wbc/lexicographic_solver.hpp"

#include <gtest/gtest.h>
extern "C" {
#include <hpipm_d_dense_qp.h>
#include <hpipm_d_dense_qp_dim.h>
#include <hpipm_d_dense_qp_ipm.h>
#include <hpipm_d_dense_qp_sol.h>
}

#include <cstdlib>
#include <limits>
#include <random>

using namespace hc;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using wbc::WeightedRows;

namespace {

wbc::LexicographicSolver makeSolver(const std::string& backend = "proxqp") {
  wbc::LexSettings ls;
  if (const char* e = std::getenv("HC_LEX_EPS")) ls.epsilon = std::atof(e);
  qp::DenseQpSettings qs;
  if (const char* it = std::getenv("HC_LEX_ITER")) qs.max_iter = std::atoi(it);
  if (const char* tol = std::getenv("HC_LEX_TOL")) qs.tol = std::atof(tol);
  return wbc::LexicographicSolver(qp::makeDenseQpBackend(backend, qs), ls);
}

WeightedRows rows(std::initializer_list<std::initializer_list<double>> B, std::initializer_list<double> r, double w = 1.0) {
  WeightedRows L;
  L.B.resize(static_cast<Eigen::Index>(B.size()), static_cast<Eigen::Index>(B.begin()->size()));
  int i = 0;
  for (const auto& row : B) {
    int j = 0;
    for (double v : row) L.B(i, j++) = std::sqrt(w) * v;
    ++i;
  }
  L.r = Eigen::Map<const VectorXd>(r.begin(), static_cast<Eigen::Index>(r.size())) * std::sqrt(w);
  return L;
}

WeightedRows stack(const std::vector<WeightedRows>& parts) {
  WeightedRows s;
  Eigen::Index m = 0, n = parts.front().B.cols();
  for (const auto& p : parts) m += p.B.rows();
  s.B.resize(m, n);
  s.r.resize(m);
  m = 0;
  for (const auto& p : parts) {
    s.B.middleRows(m, p.B.rows()) = p.B;
    s.r.segment(m, p.B.rows()) = p.r;
    m += p.B.rows();
  }
  return s;
}

const MatrixXd kNoMat(0, 4);
const VectorXd kNoVec(0);

// Independent reference: a cascade over z itself, solved by HPIPM's dense IPM called DIRECTLY through its
// C API (equalities E z = e as equalities, higher levels kept within a band |B_j z - B_j z_j*| <= delta).
// It shares no code with the null-space solver or the DenseQpBackend adapters: no null space, no QR, no
// inherited-tolerance clamping. (A ProxQP reference converged on only 3-8 of 40 trials at tolerances
// 1e-8..1e-10 on these degenerate cascades, so it cannot serve as the reference; recorded in BENCHMARKS.)
VectorXd hpipmDenseEq(const MatrixXd& H, const VectorXd& g, const MatrixXd& A, const VectorXd& b, const MatrixXd& C,
                      const VectorXd& l, const VectorXd& u, bool* ok) {
  const int nv = static_cast<int>(H.rows()), ne = static_cast<int>(A.rows()), ng = static_cast<int>(C.rows());
  std::vector<char> dm(d_dense_qp_dim_memsize());
  d_dense_qp_dim dim;
  d_dense_qp_dim_create(&dim, dm.data());
  d_dense_qp_dim_set_all(nv, ne, 0, ng, 0, &dim);
  std::vector<char> qm(d_dense_qp_memsize(&dim)), sm(d_dense_qp_sol_memsize(&dim)), am(d_dense_qp_ipm_arg_memsize(&dim));
  d_dense_qp qp;
  d_dense_qp_sol sol;
  d_dense_qp_ipm_arg arg;
  d_dense_qp_create(&dim, &qp, qm.data());
  d_dense_qp_sol_create(&dim, &sol, sm.data());
  d_dense_qp_ipm_arg_create(&dim, &arg, am.data());
  d_dense_qp_ipm_arg_set_default(ROBUST, &arg);
  double tol = 1e-10;
  int it = 1000;
  d_dense_qp_ipm_arg_set_tol_stat(&tol, &arg);
  d_dense_qp_ipm_arg_set_tol_eq(&tol, &arg);
  d_dense_qp_ipm_arg_set_tol_ineq(&tol, &arg);
  d_dense_qp_ipm_arg_set_tol_comp(&tol, &arg);
  d_dense_qp_ipm_arg_set_iter_max(&it, &arg);
  std::vector<char> wm(d_dense_qp_ipm_ws_memsize(&dim, &arg));
  d_dense_qp_ipm_ws ws;
  d_dense_qp_ipm_ws_create(&dim, &arg, &ws, wm.data());
  MatrixXd Hc = H, Ac = A, Cc = C;
  VectorXd gc = g, bc = b, lg(ng), ug(ng), lm(ng), um(ng);
  for (int i = 0; i < ng; ++i) {
    lm(i) = l(i) > -qp::kInf ? 1.0 : 0.0;
    um(i) = u(i) < qp::kInf ? 1.0 : 0.0;
    lg(i) = lm(i) > 0 ? l(i) : 0.0;
    ug(i) = um(i) > 0 ? u(i) : 0.0;
  }
  d_dense_qp_set_H(Hc.data(), &qp);
  d_dense_qp_set_g(gc.data(), &qp);
  if (ne > 0) {
    d_dense_qp_set_A(Ac.data(), &qp);
    d_dense_qp_set_b(bc.data(), &qp);
  }
  if (ng > 0) {
    d_dense_qp_set_C(Cc.data(), &qp);
    d_dense_qp_set_lg(lg.data(), &qp);
    d_dense_qp_set_ug(ug.data(), &qp);
    d_dense_qp_set_lg_mask(lm.data(), &qp);
    d_dense_qp_set_ug_mask(um.data(), &qp);
  }
  d_dense_qp_ipm_solve(&qp, &sol, &arg, &ws);
  int status = -1;
  d_dense_qp_ipm_get_status(&ws, &status);
  if (status != 0) *ok = false;
  VectorXd z(nv);
  d_dense_qp_sol_get_v(&sol, z.data());
  return z;
}

VectorXd referenceCascade(const MatrixXd& E, const VectorXd& e, const MatrixXd& C, const VectorXd& l, const VectorXd& u,
                          const std::vector<WeightedRows>& levels, bool* all_solved) {
  const Eigen::Index n = E.cols();
  const double delta = 1e-7;
  MatrixXd Cr = C;
  VectorXd lr = l, ur = u;
  VectorXd z = VectorXd::Zero(n);
  for (const auto& L : levels) {
    const MatrixXd H = L.B.transpose() * L.B + 1e-10 * MatrixXd::Identity(n, n);
    const VectorXd g = -L.B.transpose() * L.r;
    z = hpipmDenseEq(H, g, E, e, Cr, lr, ur, all_solved);
    const VectorXd bz = L.B * z;
    MatrixXd C2(Cr.rows() + L.B.rows(), n);
    C2 << Cr, L.B;
    VectorXd l2(lr.size() + bz.size()), u2(ur.size() + bz.size());
    l2 << lr, bz.array() - delta;
    u2 << ur, bz.array() + delta;
    Cr = C2;
    lr = l2;
    ur = u2;
  }
  return z;
}

}  // namespace

TEST(Lexicographic, HigherPriorityWinsConflictsExactlyAndWeightedModeCompromises) {
  // z0 = 1 (level 1) conflicts with z0 = 3 (level 2); z1 = 2 (level 2) is free.
  const WeightedRows l1 = rows({{1, 0, 0, 0}}, {1});
  const WeightedRows l2 = rows({{1, 0, 0, 0}, {0, 1, 0, 0}}, {3, 2});
  for (const char* backend : {"proxqp", "hpipm"}) {
    auto s = makeSolver(backend);
    VectorXd z;
    const auto info = s.solve(kNoMat, kNoVec, kNoMat, kNoVec, kNoVec, {l1, l2}, z);
    ASSERT_EQ(info.status, wbc::LexStatus::Ok) << backend;
    EXPECT_NEAR(z(0), 1.0, 1e-8) << backend;  // strict: level 2 cannot move it at all
    EXPECT_NEAR(z(1), 2.0, 1e-8) << backend;
    EXPECT_EQ(info.levels[0].dof_after, 3);
    // Weighted mode (one level, equal weights): the least-squares compromise z0 = 2.
    const auto w = s.solve(kNoMat, kNoVec, kNoMat, kNoVec, kNoVec, {stack({l1, l2})}, z);
    ASSERT_EQ(w.status, wbc::LexStatus::Ok);
    EXPECT_NEAR(z(0), 2.0, 1e-8) << backend;
  }
}

TEST(Lexicographic, WeightsSetTheCompromiseWithinALevel) {
  // min 1 (z0 - 1)^2 + 3 (z0 - 3)^2  =>  z0 = (1*1 + 3*3) / 4 = 2.5
  const WeightedRows a = rows({{1, 0, 0, 0}}, {1}, 1.0), b = rows({{1, 0, 0, 0}}, {3}, 3.0);
  auto s = makeSolver();
  VectorXd z;
  ASSERT_EQ(s.solve(kNoMat, kNoVec, kNoMat, kNoVec, kNoVec, {stack({a, b})}, z).status, wbc::LexStatus::Ok);
  EXPECT_NEAR(z(0), 2.5, 1e-8);
}

TEST(Lexicographic, RankDeficientAndRedundantLevelsRemoveOnlyIndependentDirections) {
  // Level 1: a duplicated row, a scaled copy and a zero row: rank 1, so 3 of 4 directions remain.
  const WeightedRows l1 = rows({{1, 1, 0, 0}, {1, 1, 0, 0}, {2, 2, 0, 0}, {0, 0, 0, 0}}, {2, 2, 4, 0});
  const WeightedRows l2 = rows({{1, -1, 0, 0}, {0, 0, 1, 0}}, {1, 5});
  auto s = makeSolver();
  VectorXd z;
  const auto info = s.solve(kNoMat, kNoVec, kNoMat, kNoVec, kNoVec, {l1, l2}, z);
  ASSERT_EQ(info.status, wbc::LexStatus::Ok);
  EXPECT_EQ(info.levels[0].dof_after, 3);
  EXPECT_EQ(info.levels[1].dof_after, 1);
  EXPECT_NEAR(z(0) + z(1), 2.0, 1e-8);
  EXPECT_NEAR(z(0) - z(1), 1.0, 1e-8);
  EXPECT_NEAR(z(2), 5.0, 1e-8);
}

TEST(Lexicographic, InfeasibleLowerLevelKeepsItsResidualAndHardBoundsHold) {
  // Hard: z0 <= 1. Level 1 wants z1 = 0; level 2 wants z0 = 4 (infeasible) and z1 = 9 (conflicts with 1).
  MatrixXd C(1, 4);
  C << 1, 0, 0, 0;
  const VectorXd l = VectorXd::Constant(1, -qp::kInf), u = VectorXd::Constant(1, 1.0);
  const WeightedRows l1 = rows({{0, 1, 0, 0}}, {0});
  const WeightedRows l2 = rows({{1, 0, 0, 0}, {0, 1, 0, 0}}, {4, 9});
  auto s = makeSolver();
  VectorXd z;
  const auto info = s.solve(kNoMat, kNoVec, C, l, u, {l1, l2}, z);
  ASSERT_EQ(info.status, wbc::LexStatus::Ok);
  EXPECT_NEAR(z(0), 1.0, 1e-7);  // pressed against the hard bound
  EXPECT_NEAR(z(1), 0.0, 1e-8);  // level 1 untouched
  EXPECT_LE(info.inequality_violation, 1e-8);
}

TEST(Lexicographic, InconsistentHardEqualitiesAreReportedNotSolved) {
  MatrixXd E(2, 4);
  E << 1, 0, 0, 0, 1, 0, 0, 0;
  VectorXd e(2);
  e << 1, 2;  // z0 = 1 and z0 = 2
  auto s = makeSolver();
  VectorXd z;
  const auto info = s.solve(E, e, kNoMat, kNoVec, kNoVec, {rows({{0, 1, 0, 0}}, {1})}, z);
  EXPECT_EQ(info.status, wbc::LexStatus::InconsistentEqualities);
}

namespace {
// Backend stub that fails on a chosen call (to exercise the later-level failure path).
class FailingBackend final : public qp::DenseQpBackend {
 public:
  explicit FailingBackend(int fail_call) : fail_call_(fail_call) {}
  qp::DenseQpInfo solve(const MatrixXd& H, const VectorXd& g, const MatrixXd& C, const VectorXd& l, const VectorXd& u, VectorXd& y) override {
    qp::DenseQpInfo i = inner_.solve(H, g, C, l, u, y);
    if (++calls_ == fail_call_) i.ok = false;
    return i;
  }
  const char* name() const override { return "failing"; }

 private:
  qp::ProxQpDenseBackend inner_;
  int fail_call_, calls_ = 0;
};
}  // namespace

TEST(Lexicographic, LaterLevelFailureReturnsTheSolutionOfTheHigherLevels) {
  const WeightedRows l1 = rows({{1, 0, 0, 0}}, {1});
  const WeightedRows l2 = rows({{0, 1, 0, 0}}, {7});
  wbc::LexicographicSolver s(std::make_unique<FailingBackend>(2));
  VectorXd z;
  const auto info = s.solve(kNoMat, kNoVec, kNoMat, kNoVec, kNoVec, {l1, l2}, z);
  EXPECT_EQ(info.status, wbc::LexStatus::LaterLevelQpFailure);
  EXPECT_EQ(info.failed_level, 1);
  EXPECT_NEAR(z(0), 1.0, 1e-8);  // level 1 holds
  EXPECT_NEAR(z(1), 0.0, 1e-8);  // level 2 not applied
}

TEST(Lexicographic, RandomConstrainedProblemsMatchTheIndependentCascade) {
  std::mt19937_64 rng(11);
  std::normal_distribution<double> nd;
  std::uniform_real_distribution<double> ud(0.05, 1.0);
  auto randn = [&](Eigen::Index r, Eigen::Index c) {
    MatrixXd M(r, c);
    for (Eigen::Index i = 0; i < M.size(); ++i) M.data()[i] = nd(rng);
    return M;
  };
  double worst_level = 0.0, worst_eq = 0.0, worst_in = 0.0;
  int ref_failures = 0;
  int proxqp_failures = 0;
  for (const char* backend : {"hpipm", "proxqp"}) {
    const bool reference_backend = std::string(backend) == "hpipm";
    for (int trial = 0; trial < 40; ++trial) {
      const Eigen::Index n = 14, me = 4, mc = 10;
      const MatrixXd E = randn(me, n);
      const VectorXd z0 = randn(n, 1);
      const VectorXd e = E * z0;
      const MatrixXd C = randn(mc, n);
      VectorXd l(mc), u(mc);
      for (Eigen::Index i = 0; i < mc; ++i) {
        const double cz = (C * z0)(i);
        l(i) = i % 3 == 0 ? -qp::kInf : cz - ud(rng);
        u(i) = i % 3 == 1 ? qp::kInf : cz + ud(rng);
      }
      std::vector<WeightedRows> levels;
      for (int k = 0; k < 3; ++k) {
        WeightedRows L;
        L.B = randn(3, n);
        if (k == 1) L.B.row(2) = 2.0 * L.B.row(0);  // a redundant row
        L.r = 5.0 * randn(3, 1);
        levels.push_back(L);
      }
      auto s = makeSolver(backend);
      VectorXd z;
      const auto info = s.solve(E, e, C, l, u, levels, z);
      if (!reference_backend) {
        // ProxQP as the level-QP backend: measured, not asserted (BENCHMARKS "M4"): on these degenerate
        // reduced QPs it often stops at its iteration cap.
        if (info.status != wbc::LexStatus::Ok) ++proxqp_failures;
        continue;
      }
      ASSERT_EQ(info.status, wbc::LexStatus::Ok) << backend << " trial " << trial;
      bool ref_ok = true;
      const VectorXd zr = referenceCascade(E, e, C, l, u, levels, &ref_ok);
      if (!ref_ok) {
        ++ref_failures;
        continue;  // the reference itself did not converge: no verdict on this trial (counted)
      }
      for (std::size_t k = 0; k < levels.size(); ++k) {
        const double ro = (levels[k].B * z - levels[k].r).norm(), rr = (levels[k].B * zr - levels[k].r).norm();
        worst_level = std::max(worst_level, std::abs(ro - rr) / std::max(1.0, rr));
      }
      worst_eq = std::max(worst_eq, info.equality_residual);
      worst_in = std::max(worst_in, info.inequality_violation);
    }
  }
  std::printf("  [random] ProxQP backend: %d of 40 problems not solved (level QP iteration cap)\n", proxqp_failures);
  std::printf("  [random] worst |level residual - reference| (rel) %.2e, equality residual %.2e, inequality violation %.2e; "
              "reference did not converge on %d trials\n", worst_level, worst_eq, worst_in, ref_failures);
  EXPECT_EQ(ref_failures, 0);
  EXPECT_LE(worst_level, 1e-6);  // the reference keeps higher levels within a 1e-7 band
  EXPECT_LE(worst_eq, 1e-9);
  EXPECT_LE(worst_in, 1e-7);
}

// ---- Regularization bias (review finding 1; MATHEMATICS §11 "Regularization bias") -------------------------
// Level 1 wants z0 = r (weight w); the hard row z0 <= delta z1 couples it to z1, a direction level 1 leaves free
// (so it carries the regularization eps/2 z1^2). Exact lexicographic optimum: z0 = r (z1 >= r / delta is
// feasible), and level 2 (z1 -> 0) then picks z1 = r / delta. The one-shot regularized level instead solves
//   min w/2 (delta z1 - r)^2 + eps/2 z1^2  =>  z0 = r w delta^2 / (w delta^2 + eps),
// a bias of r eps / (w delta^2 + eps) that the strict hierarchy then PRESERVES (level 2 cannot repair it).
namespace {
struct CoupledCase {
  double w, delta;
};
std::vector<WeightedRows> coupledLevels(double w, double r) {
  return {rows({{1, 0, 0}}, {r}, w), rows({{0, 1, 0}, {0, 0, 1}}, {0, 5})};
}
}  // namespace

TEST(Lexicographic, RegularizationBiasesALevelWhenInequalitiesCoupleItToFreeDirections) {
  const double eps = 1e-7, r = 1.0;  // eps: the WBC's operational value (WbcSettings::lex)
  for (const CoupledCase c : {CoupledCase{1.0, 1e-3}, CoupledCase{1e-4, 1.0}, CoupledCase{1.0, 1e-2}}) {
    MatrixXd C(2, 3);
    C << 1, -c.delta, 0,  // z0 - delta z1 <= 0
        0, 1, 0;          // z1 <= 2 r / delta (bounded, inactive at the optimum)
    const VectorXd l = VectorXd::Constant(2, -qp::kInf);
    VectorXd u(2);
    u << 0.0, 2.0 * r / c.delta;
    const MatrixXd E(0, 3);
    const VectorXd e(0);
    const double bias = r * eps / (c.w * c.delta * c.delta + eps);
    for (int refine : {0, 50}) {
      wbc::LexSettings ls;
      ls.epsilon = eps;
      ls.refine_max_iter = refine;
      ls.refine_tol = 1e-10;  // = the level QP's stationarity tolerance (its noise floor: a tighter one cannot be met)
      wbc::LexicographicSolver s(qp::makeDenseQpBackend("hpipm", qp::DenseQpSettings{1e-10, 200, 3}), ls);
      VectorXd z;
      const auto& info = s.solve(E, e, C, l, u, coupledLevels(c.w, r), z);
      ASSERT_EQ(info.status, wbc::LexStatus::Ok);
      EXPECT_LE(info.inequality_violation, 1e-8);
      EXPECT_GT(info.levels[0].free_motion, 0.1 * r);  // the coupling moved the free direction
      if (refine == 0) {
        // The one-shot level matches the closed-form biased optimum, and level 2 keeps the bias.
        EXPECT_NEAR(z(0), r - bias, 1e-6 * r + 1e-3 * bias) << "w " << c.w << " delta " << c.delta;
        EXPECT_NEAR(info.levels[0].reg_stationarity, eps * (r - bias) / c.delta, 1e-3 * eps / c.delta);
        std::printf("  [bias] w %.0e delta %.0e eps %.0e: one-shot z0 = %.9f (exact 1), bias %.3e (closed form %.3e)\n", c.w, c.delta,
                    eps, z(0), r - z(0), bias);
      } else {
        // Proximal-point refinement: the exact lexicographic optimum; level 2 then takes z1 = r / delta.
        // Accuracy: the level QP resolves the flat (eps-curvature) directions only to about tol / eps, which
        // limits each proximal step; the bias is removed down to ~1e-6 (from up to 9e-2).
        EXPECT_NEAR(z(0), r, std::min(1e-5 * r, 1e-2 * bias)) << "w " << c.w << " delta " << c.delta;
        EXPECT_NEAR(z(1), r / c.delta, 1e-4 * r / c.delta);
        EXPECT_NEAR(z(2), 5.0, 1e-8);
        EXPECT_GE(info.levels[0].refine_iterations, 1);
        EXPECT_LT(info.levels[0].refine_iterations, 50);  // stopped by its criterion, not the cap
        EXPECT_NEAR(info.levels[0].refine_shift, std::sqrt(c.w) * bias, 1e-6 + 1e-3 * std::sqrt(c.w) * bias);  // = the measured bias
        std::printf("  [bias] refined in %d proximal iterations: z0 - 1 = %.2e, regularization stationarity %.2e\n",
                    info.levels[0].refine_iterations, z(0) - r, info.levels[0].reg_stationarity);
      }
    }
  }
}

TEST(Lexicographic, RefinementCostsNothingWhenNoInequalityCouplesALevel) {
  // Same problem with r < 0: z0 = r satisfies z0 <= delta z1 at z1 = 0, so the regularized optimum has Z^T y = 0
  // and is exact; no refinement solve happens.
  MatrixXd C(1, 3);
  C << 1, -1e-3, 0;
  const VectorXd l = VectorXd::Constant(1, -qp::kInf), u = VectorXd::Zero(1);
  wbc::LexSettings ls;
  ls.epsilon = 1e-7;
  ls.refine_max_iter = 50;
  wbc::LexicographicSolver s(qp::makeDenseQpBackend("hpipm", qp::DenseQpSettings{1e-10, 200, 3}), ls);
  VectorXd z;
  const auto& info = s.solve(MatrixXd(0, 3), VectorXd(0), C, l, u, coupledLevels(1.0, -1.0), z);
  ASSERT_EQ(info.status, wbc::LexStatus::Ok);
  EXPECT_NEAR(z(0), -1.0, 1e-8);
  EXPECT_LE(info.levels[0].free_motion, 1e-8);
  EXPECT_EQ(info.levels[0].refine_iterations, 0);
  EXPECT_EQ(info.levels[1].refine_iterations, 0);
}

TEST(Lexicographic, RandomProblemsAtTheWbcEpsilonMatchTheCascadeOnlyWithRefinement) {
  // The random cascade of RandomConstrainedProblemsMatchTheIndependentCascade, at the WBC's eps = 1e-7.
  std::mt19937_64 rng(11);
  std::normal_distribution<double> nd;
  std::uniform_real_distribution<double> ud(0.05, 1.0);
  auto randn = [&](Eigen::Index r, Eigen::Index c) {
    MatrixXd M(r, c);
    for (Eigen::Index i = 0; i < M.size(); ++i) M.data()[i] = nd(rng);
    return M;
  };
  double worst[2] = {0.0, 0.0};
  int iters = 0, ref_failures = 0;
  for (int trial = 0; trial < 40; ++trial) {
    const Eigen::Index n = 14, me = 4, mc = 10;
    const MatrixXd E = randn(me, n);
    const VectorXd z0 = randn(n, 1);
    const VectorXd e = E * z0;
    const MatrixXd C = randn(mc, n);
    VectorXd l(mc), u(mc);
    for (Eigen::Index i = 0; i < mc; ++i) {
      const double cz = (C * z0)(i);
      l(i) = i % 3 == 0 ? -qp::kInf : cz - ud(rng);
      u(i) = i % 3 == 1 ? qp::kInf : cz + ud(rng);
    }
    std::vector<WeightedRows> levels;
    for (int k = 0; k < 3; ++k) {
      WeightedRows L;
      L.B = randn(3, n);
      if (k == 1) L.B.row(2) = 2.0 * L.B.row(0);
      L.r = 5.0 * randn(3, 1);
      levels.push_back(L);
    }
    bool ref_ok = true;
    const VectorXd zr = referenceCascade(E, e, C, l, u, levels, &ref_ok);
    if (!ref_ok) {
      ++ref_failures;
      continue;
    }
    for (int refine : {0, 1}) {
      wbc::LexSettings ls;
      ls.epsilon = 1e-7;
      ls.refine_max_iter = refine ? 20 : 0;
      ls.refine_tol = 1e-10;
      wbc::LexicographicSolver s(qp::makeDenseQpBackend("hpipm", qp::DenseQpSettings{1e-10, 200, 3}), ls);
      VectorXd z;
      const auto& info = s.solve(E, e, C, l, u, levels, z);
      ASSERT_EQ(info.status, wbc::LexStatus::Ok) << "trial " << trial;
      for (std::size_t k = 0; k < levels.size(); ++k) {
        const double ro = (levels[k].B * z - levels[k].r).norm(), rr = (levels[k].B * zr - levels[k].r).norm();
        worst[refine] = std::max(worst[refine], std::abs(ro - rr) / std::max(1.0, rr));
        if (refine) iters += info.levels[k].refine_iterations;
      }
    }
  }
  std::printf("  [random, eps 1e-7] worst |level residual - reference| (rel): one-shot %.2e, refined %.2e (%d refinement solves over "
              "40 x 3 levels); reference did not converge on %d trials\n", worst[0], worst[1], iters, ref_failures);
  EXPECT_EQ(ref_failures, 0);
  EXPECT_LE(worst[1], 1e-6);
}

// D-054: a regularization centre (the previous tick's solution) changes only the directions no level determines. With an
// equality and a box, every level's achieved rows are the same as without it, the hard rows hold, and the free direction
// left after the last level follows the centre instead of the minimum-norm point.
TEST(Lexicographic, RegularizationCentreMovesOnlyUndeterminedDirections) {
  // z in R^4: hard z0 + z1 = 1 and 0 <= z2 <= 5; level 1: z0 = 0.3; level 2: z2 = 4 (achievable); z3 is free.
  MatrixXd E(1, 4);
  E << 1, 1, 0, 0;
  VectorXd e(1);
  e << 1;
  MatrixXd C(1, 4);
  C << 0, 0, 1, 0;
  VectorXd l(1), u(1);
  l << 0;
  u << 5;
  const WeightedRows l1 = rows({{1, 0, 0, 0}}, {0.3});
  const WeightedRows l2 = rows({{0, 0, 1, 0}}, {4.0});
  for (const char* backend : {"proxqp", "hpipm"}) {
    auto s = makeSolver(backend);
    VectorXd z0, z1;
    ASSERT_EQ(s.solve(E, e, C, l, u, {l1, l2}, z0).status, wbc::LexStatus::Ok);
    VectorXd centre(4);
    centre << -7, 9, 1, 2.5;  // far from the solution in the determined directions
    ASSERT_EQ(s.solve(E, e, C, l, u, {l1, l2}, z1, &centre).status, wbc::LexStatus::Ok);
    // Achieved rows and hard rows unchanged (the centre's pull is eps-weighted, so the determined values are exact
    // to the QP tolerance).
    EXPECT_NEAR(z1(0), z0(0), 1e-6) << backend;
    EXPECT_NEAR(z1(2), z0(2), 1e-6) << backend;
    EXPECT_NEAR(z1(0) + z1(1), 1.0, 1e-9) << backend;
    // The undetermined z3: minimum norm (0) without the centre; the centre's value with it. Its curvature is eps alone,
    // so the level QP resolves it only to about tol / eps (a few percent here).
    EXPECT_NEAR(z0(3), 0.0, 0.05) << backend;
    EXPECT_NEAR(z1(3), 2.5, 0.05) << backend;
  }
}
