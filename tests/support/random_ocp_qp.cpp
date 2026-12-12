#include "support/random_ocp_qp.hpp"

#include <cmath>
#include <random>
#include <vector>

namespace hc::test {

using Eigen::MatrixXd;
using Eigen::VectorXd;

bool isStance(const RandomQpOptions& opt, int k) {
  return !opt.contact_schedule || (((k + opt.schedule_phase) / opt.segment) % 2 == 0);
}

namespace {

int nEqRows(const RandomQpOptions& o) { return o.n_equality + (o.near_rank_deficient && o.n_equality > 0 ? 1 : 0); }

// Row layout of the general constraints at stages k < N: [two-sided general | cone | equality].
int coneRow(const RandomQpOptions& o, int i) { return o.n_general + i; }
int eqRow(const RandomQpOptions& o, int i) { return o.n_general + o.n_cone + i; }

void applySchedule(const RandomQpOptions& opt, ocp::OcpQp& qp) {
  for (int k = 0; k < qp.horizon(); ++k) {
    auto& s = qp.stage(k);
    const bool stance = isStance(opt, k);
    for (int i = 0; i < opt.n_cone; ++i) {
      s.mask_lg(coneRow(opt, i)) = 0.0;  // cone rows are one-sided (upper only)
      s.mask_ug(coneRow(opt, i)) = stance ? 1.0 : 0.0;
    }
    for (int i = 0; i < nEqRows(opt); ++i) {
      s.mask_lg(eqRow(opt, i)) = stance ? 1.0 : 0.0;
      s.mask_ug(eqRow(opt, i)) = stance ? 1.0 : 0.0;
    }
  }
}

}  // namespace

ocp::OcpQp makeRandomOcpQp(const RandomQpOptions& o) { return makeRandomOcp(o).qp; }

RandomOcp makeRandomOcp(const RandomQpOptions& o) {
  std::mt19937 rng(o.seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  std::uniform_real_distribution<double> ud(0.0, 1.0);
  auto randn = [&](int r, int c) { MatrixXd m(r, c); for (int i = 0; i < m.size(); ++i) m.data()[i] = nd(rng); return m; };
  auto randv = [&](int n) { VectorXd v(n); for (int i = 0; i < n; ++i) v(i) = nd(rng); return v; };
  auto pow10u = [&](double e) { return std::pow(10.0, e * (2.0 * ud(rng) - 1.0)); };

  const int n_rows = o.n_general + o.n_cone + nEqRows(o);
  std::vector<ocp::StageDims> dims(static_cast<std::size_t>(o.N + 1));
  for (int k = 0; k <= o.N; ++k) {
    auto& d = dims[static_cast<std::size_t>(k)];
    d.nx = o.nx;
    d.nu = k < o.N ? o.nu : 0;
    d.nbu = d.nu;
    d.nbx = k == 0 ? 0 : std::min(o.nbx, o.nx);
    if (k == o.N && o.infeasible && d.nbx == 0) d.nbx = 1;
    d.ng = k < o.N ? n_rows : 0;
  }
  ocp::OcpQp qp(dims);
  std::vector<MatrixXd> Ms;
  {
    std::mt19937 rng_m(o.seed * 7919u + 13u);  // separate stream: gamma = 0 leaves the QP unchanged
    std::normal_distribution<double> ndm;
    for (int k = 0; k < o.N; ++k) {
      MatrixXd M(o.nx, o.nx);
      for (int i = 0; i < M.size(); ++i) M.data()[i] = ndm(rng_m) / std::sqrt(static_cast<double>(o.nx));
      Ms.push_back(M);
    }
  }

  VectorXd T(o.nx);
  for (int i = 0; i < o.nx; ++i) T(i) = pow10u(o.state_scale_exp);

  // Dynamics and nominal trajectory.
  std::vector<VectorXd> xb(static_cast<std::size_t>(o.N + 1)), ub(static_cast<std::size_t>(o.N));
  xb[0] = T.asDiagonal() * (0.5 * randv(o.nx));
  for (int k = 0; k < o.N; ++k) {
    auto& s = qp.stage(k);
    const MatrixXd Ap = MatrixXd::Identity(o.nx, o.nx) + (0.3 / std::sqrt(o.nx)) * randn(o.nx, o.nx);
    s.A = T.asDiagonal() * Ap * T.cwiseInverse().asDiagonal();
    s.B = T.asDiagonal() * (0.3 / std::sqrt(o.nu)) * randn(o.nx, o.nu);
    s.b = T.asDiagonal() * (0.05 * randv(o.nx));
    VectorXd u = 0.3 * randv(o.nu);
    if (!isStance(o, k)) u.head(o.n_wrench).setZero();  // swing: wrench inputs are zero
    ub[static_cast<std::size_t>(k)] = u;
    VectorXd next = s.A * xb[static_cast<std::size_t>(k)] + s.B * u + s.b;
    if (o.gamma != 0.0) next += o.gamma * (Ms[static_cast<std::size_t>(k)] * xb[static_cast<std::size_t>(k)]).array().tanh().matrix();
    xb[static_cast<std::size_t>(k + 1)] = next;
  }
  qp.x0() = xb[0];

  // Cost: PSD stage Hessian [R S; S' Q] from M'M + 0.1 I, optionally badly scaled.
  for (int k = 0; k <= o.N; ++k) {
    auto& s = qp.stage(k);
    const int nu = qp.dims(k).nu, n = nu + o.nx;
    const MatrixXd M = randn(n, n) / std::sqrt(n);
    VectorXd w(n);
    for (int i = 0; i < n; ++i) w(i) = pow10u(o.cost_condition_exp);
    // States are scaled by T: weight them by 1/T so that the cost is O(1) in scaled coordinates.
    for (int i = 0; i < o.nx; ++i) w(nu + i) /= T(i);
    const MatrixXd H = w.asDiagonal() * (M.transpose() * M + 0.1 * MatrixXd::Identity(n, n)) * w.asDiagonal();
    s.R = H.topLeftCorner(nu, nu);
    s.S = H.topRightCorner(nu, o.nx);
    s.Q = H.bottomRightCorner(o.nx, o.nx);
    s.r = 2.0 * randv(nu).cwiseProduct(w.head(nu));
    s.q = 2.0 * randv(o.nx).cwiseProduct(w.tail(o.nx));
  }

  // Constraints around the nominal trajectory.
  for (int k = 0; k <= o.N; ++k) {
    auto& s = qp.stage(k);
    const auto& d = qp.dims(k);
    const VectorXd& x = xb[static_cast<std::size_t>(k)];
    for (int i = 0; i < d.nbu; ++i) {
      const double u = ub[static_cast<std::size_t>(k)](i);
      s.lbu(i) = u - o.margin * (0.2 + ud(rng));
      s.ubu(i) = u + o.margin * (0.2 + ud(rng));
    }
    for (int i = 0; i < d.nbx; ++i) {
      s.idxbx[static_cast<std::size_t>(i)] = i;
      s.lbx(i) = x(i) - o.margin * T(i) * (0.2 + ud(rng));
      s.ubx(i) = x(i) + o.margin * T(i) * (0.2 + ud(rng));
    }
    if (k == o.N && o.infeasible) {
      s.lbx(0) = x(0) + 1e3 * T(0);
      s.ubx(0) = x(0) + (1e3 + 1.0) * T(0);
    }
    if (d.ng == 0) continue;
    const VectorXd& u = ub[static_cast<std::size_t>(k)];
    for (int i = 0; i < o.n_general; ++i) {
      s.C.row(i) = randn(1, o.nx).cwiseProduct(T.cwiseInverse().transpose());
      s.D.row(i) = randn(1, o.nu);
      const double v = s.C.row(i).dot(x) + s.D.row(i).dot(u);
      s.lg(i) = v - o.margin * (0.2 + ud(rng));
      s.ug(i) = v + o.margin * (0.2 + ud(rng));
    }
    for (int i = 0; i < o.n_cone; ++i) {
      const int r = coneRow(o, i);
      s.D.row(r).setZero();
      s.D.row(r).head(o.n_wrench) = randn(1, o.n_wrench);
      const double v = s.D.row(r).dot(u);
      s.lg(r) = v - 1.0;  // inactive side (masked); finite as required
      s.ug(r) = v + o.margin * (0.2 + ud(rng));
    }
    for (int i = 0; i < o.n_equality; ++i) {
      const int r = eqRow(o, i);
      s.C.row(r) = randn(1, o.nx).cwiseProduct(T.cwiseInverse().transpose());
      s.D.row(r) = randn(1, o.nu);
      if (o.structured_equalities) s.D.row(r).head(o.n_wrench).setZero();
      s.lg(r) = s.ug(r) = s.C.row(r).dot(x) + s.D.row(r).dot(u);
    }
    if (o.near_rank_deficient && o.n_equality > 0) {
      const int r = eqRow(o, o.n_equality), prev = r - 1;
      s.C.row(r) = s.C.row(prev) + 1e-8 * randn(1, o.nx);
      s.D.row(r) = s.D.row(prev) + 1e-8 * randn(1, o.nu);
      s.lg(r) = s.ug(r) = s.C.row(r).dot(x) + s.D.row(r).dot(u);
    }
  }
  applySchedule(o, qp);
  // Swing stages: wrench inputs fixed to zero (equality via lb == ub on the input box).
  for (int k = 0; k < o.N; ++k) {
    if (isStance(o, k)) continue;
    for (int i = 0; i < o.n_wrench; ++i) qp.stage(k).lbu(i) = qp.stage(k).ubu(i) = 0.0;
  }
  // Physical wrench magnitude: u = Su v (v: normalized inputs above). Exact change of variables.
  if (o.wrench_scale != 1.0) {
    VectorXd su = VectorXd::Ones(o.nu);
    su.head(o.n_wrench).setConstant(o.wrench_scale);
    const VectorXd isu = su.cwiseInverse();
    for (int k = 0; k < o.N; ++k) {
      auto& s = qp.stage(k);
      s.B = s.B * isu.asDiagonal();
      s.R = isu.asDiagonal() * s.R * isu.asDiagonal();
      s.S = isu.asDiagonal() * s.S;
      s.r = s.r.cwiseProduct(isu);
      s.D = s.D * isu.asDiagonal();
      for (int i = 0; i < qp.dims(k).nbu; ++i) {
        const double f = su(s.idxbu[static_cast<std::size_t>(i)]);
        s.lbu(i) *= f;
        s.ubu(i) *= f;
      }
      ub[static_cast<std::size_t>(k)] = ub[static_cast<std::size_t>(k)].cwiseProduct(su);
    }
  }
  return {std::move(qp), std::move(Ms), std::move(xb), std::move(ub)};
}

ocp::OcpQp withSoftRows(const ocp::OcpQp& hard) {
  std::vector<ocp::StageDims> dims = hard.allDims();
  const int N = hard.horizon();
  for (int k = 1; k < N; ++k) dims[static_cast<std::size_t>(k)].ns = 3;
  ocp::OcpQp qp(dims);
  qp.x0() = hard.x0();
  for (int k = 0; k <= N; ++k) {
    auto& s = qp.stage(k);
    const auto& h = hard.stage(k);
    s.A = h.A; s.B = h.B; s.b = h.b; s.Q = h.Q; s.S = h.S; s.R = h.R; s.q = h.q; s.r = h.r;
    s.idxbu = h.idxbu; s.idxbx = h.idxbx; s.lbu = h.lbu; s.ubu = h.ubu; s.lbx = h.lbx; s.ubx = h.ubx;
    s.C = h.C; s.D = h.D; s.lg = h.lg; s.ug = h.ug;
    s.mask_lbu = h.mask_lbu; s.mask_ubu = h.mask_ubu; s.mask_lbx = h.mask_lbx; s.mask_ubx = h.mask_ubx;
    s.mask_lg = h.mask_lg; s.mask_ug = h.mask_ug;
    if (k >= 1 && k < N) {
      const auto& d = dims[static_cast<std::size_t>(k)];
      s.idxs = {d.nbu + 0, 13, d.nbu + d.nbx + 0};
      const double mid = 0.5 * (s.lbx(0) + s.ubx(0));
      s.lbx(0) = mid;
      s.ubx(0) = mid + 1e-3;
      s.Zl = s.Zu = VectorXd::Constant(3, 1e-2);
      s.zl = s.zu = VectorXd::Constant(3, 10.0);
    }
  }
  return qp;
}

}  // namespace hc::test
