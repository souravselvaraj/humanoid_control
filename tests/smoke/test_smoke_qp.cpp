// M0 smoke test: HPIPM (OCP-QP interior point, BLASFEO backend) solves a small constrained
// optimal-control QP, and the result is certified independently by
//   (1) ProxQP dense (a different algorithm: proximal augmented Lagrangian), and
//   (2) an exact dense KKT solve on the active set identified from the HPIPM solution, including
//       the sign of the multipliers of active inequalities (=> KKT point of a convex QP => optimum).
//
// Problem (double integrator, N stages, dt): x = [position, velocity], u = acceleration
//   min  sum_k 1/2 x_k' Q x_k + 1/2 u_k' R u_k  +  1/2 x_N' Q_N x_N
//   s.t. x_0 = x_init                                (equality via bounds, flagged with idxbxe)
//        x_{k+1} = A x_k + B u_k                      (dynamics)
//        -u_max <= u_k <= u_max                       (input bounds, active early)
//        v_min <= x_k[1] <= v_max, k = 1..N           (velocity bound, active mid-horizon)
#include <gtest/gtest.h>

#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>

#include <proxsuite/proxqp/dense/dense.hpp>

#include <Eigen/Dense>

#include <cmath>
#include <vector>

namespace {

constexpr int kN = 20;
constexpr int kNx = 2;
constexpr int kNu = 1;
constexpr double kDt = 0.1;
constexpr double kUMax = 0.5;
// v_min is chosen so that no integer number of saturated input steps reaches it exactly
// (0.5 * 0.1 * k != 0.37). With v_min = -0.4, v_8 = 8 * dt * (-u_max) lands exactly on the bound,
// making that bound implied by x0, the dynamics and the active input bounds: a degenerate vertex
// where LICQ fails and the active-set KKT matrix below is singular.
constexpr double kVMin = -0.37;
constexpr double kVMax = 10.0;  // never active; keeps the bound two-sided

struct Problem {
  Eigen::Matrix2d A, Q, QN;
  Eigen::Vector2d B, x_init;
  double R = 0.1;
  Problem() {
    A << 1.0, kDt, 0.0, 1.0;
    B << 0.5 * kDt * kDt, kDt;
    Q = Eigen::Vector2d(10.0, 1.0).asDiagonal();
    QN = Eigen::Vector2d(100.0, 10.0).asDiagonal();
    x_init << 1.0, 0.0;
  }
};

// Stacked decision vector z = [x0, u0, x1, u1, ..., x_{N-1}, u_{N-1}, x_N].
constexpr int kNz = (kN + 1) * kNx + kN * kNu;
int xIndex(int k) { return k * (kNx + kNu); }
int uIndex(int k) { return k * (kNx + kNu) + kNx; }

struct HpipmResult {
  Eigen::VectorXd z;
  int status = -1;
  int iterations = 0;
  double res_stat = 0, res_eq = 0, res_ineq = 0, res_comp = 0;
};

HpipmResult solveWithHpipm(const Problem& p) {
  // Column-major per-stage data (Eigen default storage is column-major, as HPIPM expects).
  Eigen::Matrix2d A = p.A, Q = p.Q, QN = p.QN;
  Eigen::Vector2d B = p.B, b = Eigen::Vector2d::Zero(), q = Eigen::Vector2d::Zero();
  double R = p.R, r = 0.0, S[kNx] = {0.0, 0.0};
  Eigen::Vector2d x_init = p.x_init;
  int idx_x0[kNx] = {0, 1}, idx_v[1] = {1}, idx_u[1] = {0};
  double lbu = -kUMax, ubu = kUMax, lbv = kVMin, ubv = kVMax;

  std::vector<int> nx(kN + 1, kNx), nu(kN + 1, kNu), nbx(kN + 1, 1), nbu(kN + 1, kNu), ng(kN + 1, 0), ns(kN + 1, 0);
  nu[kN] = 0;
  nbu[kN] = 0;
  nbx[0] = kNx;  // x0 fixed through lb = ub

  std::vector<double*> hA(kN, A.data()), hB(kN, B.data()), hb(kN, b.data());
  std::vector<double*> hQ(kN + 1, Q.data()), hS(kN + 1, S), hR(kN + 1, &R), hq(kN + 1, q.data()), hr(kN + 1, &r);
  hQ[kN] = QN.data();
  std::vector<int*> hidxbx(kN + 1, idx_v), hidxbu(kN + 1, idx_u);
  std::vector<double*> hlbx(kN + 1, &lbv), hubx(kN + 1, &ubv), hlbu(kN + 1, &lbu), hubu(kN + 1, &ubu);
  hidxbx[0] = idx_x0;
  hlbx[0] = x_init.data();
  hubx[0] = x_init.data();
  std::vector<double*> none_d(kN + 1, nullptr);

  std::vector<char> dim_mem(d_ocp_qp_dim_memsize(kN));
  d_ocp_qp_dim dim;
  d_ocp_qp_dim_create(kN, &dim, dim_mem.data());
  d_ocp_qp_dim_set_all(nx.data(), nu.data(), nbx.data(), nbu.data(), ng.data(), ns.data(), &dim);
  d_ocp_qp_dim_set_nbxe(0, kNx, &dim);  // declare the x0 bounds as equalities

  std::vector<char> qp_mem(d_ocp_qp_memsize(&dim));
  d_ocp_qp qp;
  d_ocp_qp_create(&dim, &qp, qp_mem.data());
  d_ocp_qp_set_all(hA.data(), hB.data(), hb.data(), hQ.data(), hS.data(), hR.data(), hq.data(), hr.data(),
                   hidxbx.data(), hlbx.data(), hubx.data(), hidxbu.data(), hlbu.data(), hubu.data(),
                   none_d.data(), none_d.data(), none_d.data(), none_d.data(),            // C, D, lg, ug
                   none_d.data(), none_d.data(), none_d.data(), none_d.data(),            // Zl, Zu, zl, zu
                   // idxs / idxs_rev must be NULL (not arrays of NULL): HPIPM copies nb+ng entries of
                   // idxs_rev per stage whenever the outer pointer is non-NULL (x_ocp_qp.c, set_all).
                   nullptr, nullptr, none_d.data(), none_d.data(), &qp);                  // idxs, idxs_rev, ls, us
  d_ocp_qp_set_idxbxe(0, idx_x0, &qp);

  std::vector<char> sol_mem(d_ocp_qp_sol_memsize(&dim));
  d_ocp_qp_sol sol;
  d_ocp_qp_sol_create(&dim, &sol, sol_mem.data());

  std::vector<char> arg_mem(d_ocp_qp_ipm_arg_memsize(&dim));
  d_ocp_qp_ipm_arg arg;
  d_ocp_qp_ipm_arg_create(&dim, &arg, arg_mem.data());
  d_ocp_qp_ipm_arg_set_default(ROBUST, &arg);
  double tol = 1e-10;
  int iter_max = 100;
  d_ocp_qp_ipm_arg_set_tol_stat(&tol, &arg);
  d_ocp_qp_ipm_arg_set_tol_eq(&tol, &arg);
  d_ocp_qp_ipm_arg_set_tol_ineq(&tol, &arg);
  d_ocp_qp_ipm_arg_set_tol_comp(&tol, &arg);
  d_ocp_qp_ipm_arg_set_iter_max(&iter_max, &arg);

  std::vector<char> ws_mem(d_ocp_qp_ipm_ws_memsize(&dim, &arg));
  d_ocp_qp_ipm_ws ws;
  d_ocp_qp_ipm_ws_create(&dim, &arg, &ws, ws_mem.data());

  d_ocp_qp_ipm_solve(&qp, &sol, &arg, &ws);

  HpipmResult out;
  d_ocp_qp_ipm_get_status(&ws, &out.status);
  d_ocp_qp_ipm_get_iter(&ws, &out.iterations);
  d_ocp_qp_ipm_get_max_res_stat(&ws, &out.res_stat);
  d_ocp_qp_ipm_get_max_res_eq(&ws, &out.res_eq);
  d_ocp_qp_ipm_get_max_res_ineq(&ws, &out.res_ineq);
  d_ocp_qp_ipm_get_max_res_comp(&ws, &out.res_comp);
  out.z.setZero(kNz);
  for (int k = 0; k <= kN; ++k) {
    d_ocp_qp_sol_get_x(k, &sol, out.z.data() + xIndex(k));
    if (k < kN) d_ocp_qp_sol_get_u(k, &sol, out.z.data() + uIndex(k));
  }
  return out;
}

// Dense representation shared by the independent checks.
struct DenseQp {
  Eigen::MatrixXd H, Aeq, C;
  Eigen::VectorXd g, beq, lc, uc;
};

DenseQp buildDense(const Problem& p) {
  DenseQp d;
  d.H.setZero(kNz, kNz);
  d.g.setZero(kNz);
  for (int k = 0; k < kN; ++k) {
    d.H.block<kNx, kNx>(xIndex(k), xIndex(k)) = p.Q;
    d.H(uIndex(k), uIndex(k)) = p.R;
  }
  d.H.block<kNx, kNx>(xIndex(kN), xIndex(kN)) = p.QN;

  const int neq = kNx + kN * kNx;
  d.Aeq.setZero(neq, kNz);
  d.beq.setZero(neq);
  d.Aeq.block<kNx, kNx>(0, xIndex(0)).setIdentity();
  d.beq.head<kNx>() = p.x_init;
  for (int k = 0; k < kN; ++k) {
    const int row = kNx + k * kNx;
    d.Aeq.block<kNx, kNx>(row, xIndex(k)) = p.A;
    d.Aeq.block<kNx, kNu>(row, uIndex(k)) = p.B;
    d.Aeq.block<kNx, kNx>(row, xIndex(k + 1)) = -Eigen::Matrix2d::Identity();
  }

  // Inequalities as selection rows: u_k (k = 0..N-1) and velocity x_k[1] (k = 1..N).
  const int nin = kN + kN;
  d.C.setZero(nin, kNz);
  d.lc.setZero(nin);
  d.uc.setZero(nin);
  for (int k = 0; k < kN; ++k) {
    d.C(k, uIndex(k)) = 1.0;
    d.lc(k) = -kUMax;
    d.uc(k) = kUMax;
    d.C(kN + k, xIndex(k + 1) + 1) = 1.0;
    d.lc(kN + k) = kVMin;
    d.uc(kN + k) = kVMax;
  }
  return d;
}

}  // namespace

TEST(SmokeQp, HpipmSolvesConstrainedOcpQp) {
  const Problem p;
  const HpipmResult h = solveWithHpipm(p);
  ASSERT_EQ(h.status, 0) << "HPIPM status (0 = SUCCESS)";
  EXPECT_LE(h.res_stat, 1e-9);
  EXPECT_LE(h.res_eq, 1e-9);
  EXPECT_LE(h.res_ineq, 1e-9);
  EXPECT_LE(h.res_comp, 1e-9);
  RecordProperty("hpipm_iterations", h.iterations);

  // The test must exercise inequalities: both bound families have to be active somewhere.
  const DenseQp d = buildDense(p);
  const Eigen::VectorXd cz = d.C * h.z;
  int active_u = 0, active_v = 0;
  for (int i = 0; i < cz.size(); ++i) {
    const bool active = std::abs(cz(i) - d.lc(i)) < 1e-6 || std::abs(cz(i) - d.uc(i)) < 1e-6;
    (i < kN ? active_u : active_v) += active ? 1 : 0;
  }
  EXPECT_GT(active_u, 0) << "input bound never active: test does not exercise inequalities";
  EXPECT_GT(active_v, 0) << "state bound never active: test does not exercise inequalities";
}

TEST(SmokeQp, HpipmAgreesWithProxQp) {
  const Problem p;
  const HpipmResult h = solveWithHpipm(p);
  ASSERT_EQ(h.status, 0);
  const DenseQp d = buildDense(p);

  proxsuite::proxqp::dense::QP<double> qp(kNz, static_cast<int>(d.Aeq.rows()), static_cast<int>(d.C.rows()));
  qp.settings.eps_abs = 1e-11;
  qp.settings.eps_rel = 0.0;
  qp.settings.max_iter = 10000;
  qp.init(d.H, d.g, d.Aeq, d.beq, d.C, d.lc, d.uc);
  qp.solve();
  ASSERT_EQ(qp.results.info.status, proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED);

  // Scale-aware agreement: |a - b| <= atol + rtol * max(|a|, |b|), elementwise.
  const double atol = 1e-7, rtol = 1e-7;
  for (int i = 0; i < kNz; ++i) {
    const double a = h.z(i), b = qp.results.x(i);
    EXPECT_LE(std::abs(a - b), atol + rtol * std::max(std::abs(a), std::abs(b))) << "z[" << i << "]";
  }
  const double cost_h = 0.5 * h.z.dot(d.H * h.z) + d.g.dot(h.z);
  const double cost_p = 0.5 * qp.results.x.dot(d.H * qp.results.x) + d.g.dot(qp.results.x);
  EXPECT_NEAR(cost_h, cost_p, 1e-9 * std::max(1.0, std::abs(cost_p)));
}

TEST(SmokeQp, HpipmSolutionSatisfiesActiveSetKkt) {
  const Problem p;
  const HpipmResult h = solveWithHpipm(p);
  ASSERT_EQ(h.status, 0);
  const DenseQp d = buildDense(p);

  // Active set from the HPIPM primal solution.
  const double act_tol = 1e-6;
  const Eigen::VectorXd cz = d.C * h.z;
  std::vector<int> rows;
  std::vector<double> rhs, side;  // side = -1 (lower bound active), +1 (upper bound active)
  for (int i = 0; i < cz.size(); ++i) {
    if (std::abs(cz(i) - d.lc(i)) < act_tol) { rows.push_back(i); rhs.push_back(d.lc(i)); side.push_back(-1.0); }
    else if (std::abs(cz(i) - d.uc(i)) < act_tol) { rows.push_back(i); rhs.push_back(d.uc(i)); side.push_back(+1.0); }
  }
  const int neq = static_cast<int>(d.Aeq.rows());
  const int nact = static_cast<int>(rows.size());
  const int ncon = neq + nact;
  Eigen::MatrixXd Ae(ncon, kNz);
  Eigen::VectorXd be(ncon);
  Ae.topRows(neq) = d.Aeq;
  be.head(neq) = d.beq;
  for (int j = 0; j < nact; ++j) {
    Ae.row(neq + j) = d.C.row(rows[static_cast<std::size_t>(j)]);
    be(neq + j) = rhs[static_cast<std::size_t>(j)];
  }

  // Exact solve of the equality-constrained QP:  [H Ae'; Ae 0] [z; nu] = [-g; be].
  Eigen::MatrixXd K = Eigen::MatrixXd::Zero(kNz + ncon, kNz + ncon);
  K.topLeftCorner(kNz, kNz) = d.H;
  K.topRightCorner(kNz, ncon) = Ae.transpose();
  K.bottomLeftCorner(ncon, kNz) = Ae;
  Eigen::VectorXd rhs_k(kNz + ncon);
  rhs_k << -d.g, be;
  const Eigen::FullPivLU<Eigen::MatrixXd> lu(K);
  ASSERT_EQ(lu.rank(), kNz + ncon) << "active-set KKT matrix singular: active constraints dependent (LICQ fails)";
  const Eigen::VectorXd sol = lu.solve(rhs_k);
  const Eigen::VectorXd z = sol.head(kNz);
  const Eigen::VectorXd nu = sol.tail(ncon);

  EXPECT_LE((z - h.z).lpNorm<Eigen::Infinity>(), 1e-7);

  // Primal feasibility of the inactive inequalities at the exact solution.
  const Eigen::VectorXd cz_exact = d.C * z;
  for (int i = 0; i < cz_exact.size(); ++i) {
    EXPECT_GE(cz_exact(i), d.lc(i) - 1e-9);
    EXPECT_LE(cz_exact(i), d.uc(i) + 1e-9);
  }
  // Dual feasibility. With stationarity H z + g + Ae' nu = 0, an active upper bound c'z <= u has
  // multiplier nu = mu >= 0 and an active lower bound c'z >= l has nu = -mu <= 0.
  for (int j = 0; j < nact; ++j) {
    const double signed_mu = side[static_cast<std::size_t>(j)] * nu(neq + j);
    EXPECT_GE(signed_mu, -1e-8) << "wrong multiplier sign on active constraint " << rows[static_cast<std::size_t>(j)];
  }
}
