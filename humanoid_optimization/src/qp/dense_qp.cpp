#include "humanoid_optimization/qp/dense_qp.hpp"

#include <proxsuite/proxqp/dense/dense.hpp>

extern "C" {
#include <hpipm_d_dense_qp.h>
#include <hpipm_d_dense_qp_dim.h>
#include <hpipm_d_dense_qp_ipm.h>
#include <hpipm_d_dense_qp_sol.h>
}

#include <chrono>
#include <stdexcept>

namespace hc::qp {

namespace {
double usSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

// ---------------------------------------------------------------- ProxQP dense -----------------------------
struct ProxQpDenseBackend::Impl {
  DenseQpSettings s;
  std::unique_ptr<proxsuite::proxqp::dense::QP<double>> qp;
  Eigen::Index n = -1, m = -1;
};

ProxQpDenseBackend::ProxQpDenseBackend(DenseQpSettings s) : impl_(std::make_unique<Impl>()) { impl_->s = s; }
ProxQpDenseBackend::~ProxQpDenseBackend() = default;

DenseQpInfo ProxQpDenseBackend::solve(const Eigen::MatrixXd& H, const Eigen::VectorXd& g, const Eigen::MatrixXd& C,
                                      const Eigen::VectorXd& l, const Eigen::VectorXd& u, Eigen::VectorXd& y) {
  DenseQpInfo info;
  const auto t0 = std::chrono::steady_clock::now();
  Impl& im = *impl_;
  const Eigen::Index n = H.rows(), m = C.rows();
  if (!im.qp || im.n != n || im.m != m) {
    im.qp = std::make_unique<proxsuite::proxqp::dense::QP<double>>(n, 0, m);
    im.qp->settings.eps_abs = im.s.tol;
    im.qp->settings.eps_rel = 0.0;
    im.qp->settings.max_iter = im.s.max_iter;
    im.qp->settings.verbose = false;
    im.qp->init(H, g, proxsuite::nullopt, proxsuite::nullopt, C, l, u);
    im.n = n;
    im.m = m;
    info.recreated = true;
  } else {
    im.qp->update(H, g, proxsuite::nullopt, proxsuite::nullopt, C, l, u);
  }
  im.qp->solve();
  info.status = static_cast<int>(im.qp->results.info.status);
  info.ok = im.qp->results.info.status == proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED;
  info.iterations = static_cast<int>(im.qp->results.info.iter);
  y = im.qp->results.x;
  info.solve_us = usSince(t0);
  return info;
}

// ---------------------------------------------------------------- HPIPM dense ------------------------------
struct HpipmDenseBackend::Impl {
  DenseQpSettings s;
  int n = -1, m = -1;
  std::vector<char> dim_mem, qp_mem, sol_mem, arg_mem, ws_mem;
  d_dense_qp_dim dim{};
  d_dense_qp qp{};
  d_dense_qp_sol sol{};
  d_dense_qp_ipm_arg arg{};
  d_dense_qp_ipm_ws ws{};
  Eigen::VectorXd lg, ug, lg_mask, ug_mask;
  Eigen::MatrixXd Hc, Cc;  // contiguous column-major copies (inputs may be expressions/blocks)
  Eigen::VectorXd gc;

  void create(int nv, int ng) {
    n = nv;
    m = ng;
    dim_mem.assign(d_dense_qp_dim_memsize(), 0);
    d_dense_qp_dim_create(&dim, dim_mem.data());
    d_dense_qp_dim_set_all(nv, 0, 0, ng, 0, &dim);
    qp_mem.assign(d_dense_qp_memsize(&dim), 0);
    d_dense_qp_create(&dim, &qp, qp_mem.data());
    sol_mem.assign(d_dense_qp_sol_memsize(&dim), 0);
    d_dense_qp_sol_create(&dim, &sol, sol_mem.data());
    arg_mem.assign(d_dense_qp_ipm_arg_memsize(&dim), 0);
    d_dense_qp_ipm_arg_create(&dim, &arg, arg_mem.data());
    d_dense_qp_ipm_arg_set_default(static_cast<hpipm_mode>(s.hpipm_mode), &arg);
    double tol = s.tol;
    int it = s.max_iter;
    d_dense_qp_ipm_arg_set_tol_stat(&tol, &arg);
    d_dense_qp_ipm_arg_set_tol_eq(&tol, &arg);
    d_dense_qp_ipm_arg_set_tol_ineq(&tol, &arg);
    d_dense_qp_ipm_arg_set_tol_comp(&tol, &arg);
    d_dense_qp_ipm_arg_set_iter_max(&it, &arg);
    ws_mem.assign(d_dense_qp_ipm_ws_memsize(&dim, &arg), 0);
    d_dense_qp_ipm_ws_create(&dim, &arg, &ws, ws_mem.data());
    lg.resize(ng);
    ug.resize(ng);
    lg_mask.resize(ng);
    ug_mask.resize(ng);
  }
};

HpipmDenseBackend::HpipmDenseBackend(DenseQpSettings s) : impl_(std::make_unique<Impl>()) { impl_->s = s; }
HpipmDenseBackend::~HpipmDenseBackend() = default;

DenseQpInfo HpipmDenseBackend::solve(const Eigen::MatrixXd& H, const Eigen::VectorXd& g, const Eigen::MatrixXd& C,
                                     const Eigen::VectorXd& l, const Eigen::VectorXd& u, Eigen::VectorXd& y) {
  DenseQpInfo info;
  const auto t0 = std::chrono::steady_clock::now();
  Impl& im = *impl_;
  const int n = static_cast<int>(H.rows()), m = static_cast<int>(C.rows());
  if (im.n != n || im.m != m) {
    im.create(n, m);
    info.recreated = true;
  }
  // Infinite sides are masked out (and zeroed so that no huge number enters the IPM arithmetic).
  for (int i = 0; i < m; ++i) {
    im.lg_mask(i) = l(i) > -kInf ? 1.0 : 0.0;
    im.ug_mask(i) = u(i) < kInf ? 1.0 : 0.0;
    im.lg(i) = im.lg_mask(i) > 0 ? l(i) : 0.0;
    im.ug(i) = im.ug_mask(i) > 0 ? u(i) : 0.0;
  }
  im.Hc = H;
  im.gc = g;
  im.Cc = C;
  d_dense_qp_set_H(im.Hc.data(), &im.qp);
  d_dense_qp_set_g(im.gc.data(), &im.qp);
  if (m > 0) {
    // d_dense_qp_set_C takes C as ng x nv column-major (it transposes into its internal Ct itself).
    d_dense_qp_set_C(im.Cc.data(), &im.qp);
    d_dense_qp_set_lg(im.lg.data(), &im.qp);
    d_dense_qp_set_ug(im.ug.data(), &im.qp);
    d_dense_qp_set_lg_mask(im.lg_mask.data(), &im.qp);
    d_dense_qp_set_ug_mask(im.ug_mask.data(), &im.qp);
  }
  d_dense_qp_ipm_solve(&im.qp, &im.sol, &im.arg, &im.ws);
  d_dense_qp_ipm_get_status(&im.ws, &info.status);
  d_dense_qp_ipm_get_iter(&im.ws, &info.iterations);
  info.ok = info.status == 0;
  y.resize(n);
  d_dense_qp_sol_get_v(&im.sol, y.data());
  info.solve_us = usSince(t0);
  return info;
}

std::unique_ptr<DenseQpBackend> makeDenseQpBackend(const std::string& name, DenseQpSettings s) {
  if (name == "proxqp") return std::make_unique<ProxQpDenseBackend>(s);
  if (name == "hpipm") return std::make_unique<HpipmDenseBackend>(s);
  throw std::invalid_argument("makeDenseQpBackend: unknown backend " + name + " (proxqp | hpipm)");
}

}  // namespace hc::qp
