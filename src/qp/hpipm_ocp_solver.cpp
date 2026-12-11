#include "qp/hpipm_ocp_solver.hpp"

#include <blasfeo_d_aux.h>
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>

#include <chrono>
#include <stdexcept>

namespace hc::qp {

using ocp::OcpQp;
using ocp::OcpQpSolution;
using ocp::StageDims;
using ocp::StageQp;

namespace {

using Clock = std::chrono::steady_clock;
double usSince(Clock::time_point t0) { return std::chrono::duration<double, std::micro>(Clock::now() - t0).count(); }

hpipm_mode toHpipm(HpipmMode m) {
  switch (m) {
    case HpipmMode::SpeedAbs: return SPEED_ABS;
    case HpipmMode::Speed: return SPEED;
    case HpipmMode::Balance: return BALANCE;
    case HpipmMode::Robust: return ROBUST;
  }
  return BALANCE;
}

// HPIPM's C API takes non-const pointers for read-only inputs.
double* ptr(const Eigen::MatrixXd& m) { return const_cast<double*>(m.data()); }
double* ptr(const Eigen::VectorXd& v) { return const_cast<double*>(v.data()); }
int* ptr(const std::vector<int>& v) { return const_cast<int*>(v.data()); }

bool validMask(const Eigen::VectorXd& m) {
  for (Eigen::Index i = 0; i < m.size(); ++i)
    if (m(i) != 0.0 && m(i) != 1.0) return false;
  return true;
}

// Active two-sided rows must have lb <= ub; values of inactive sides are ignored but must be finite.
bool boundsOrdered(const Eigen::VectorXd& lb, const Eigen::VectorXd& ub, const Eigen::VectorXd& mlb,
                   const Eigen::VectorXd& mub) {
  for (Eigen::Index i = 0; i < lb.size(); ++i)
    if (mlb(i) != 0.0 && mub(i) != 0.0 && lb(i) > ub(i)) return false;
  return true;
}

// Cheap per-solve structural check (no allocation). The detailed message is produced by
// OcpQp::validateStructure() only on failure.
bool structureMatches(const OcpQp& qp, const std::vector<StageDims>& dims) {
  if (qp.horizon() + 1 != static_cast<int>(dims.size())) return false;
  if (qp.x0().size() != dims[0].nx) return false;
  for (int k = 0; k <= qp.horizon(); ++k) {
    const StageDims& d = dims[static_cast<std::size_t>(k)];
    const StageDims& e = qp.dims(k);
    if (d.nx != e.nx || d.nu != e.nu || d.nbu != e.nbu || d.nbx != e.nbx || d.ng != e.ng || d.ns != e.ns) return false;
    const StageQp& s = qp.stage(k);
    const int nx1 = k < qp.horizon() ? dims[static_cast<std::size_t>(k + 1)].nx : 0;
    if (s.A.rows() != nx1 || s.A.cols() != d.nx || s.B.rows() != nx1 || s.B.cols() != d.nu || s.b.size() != nx1) return false;
    if (s.Q.rows() != d.nx || s.Q.cols() != d.nx || s.S.rows() != d.nu || s.S.cols() != d.nx) return false;
    if (s.R.rows() != d.nu || s.R.cols() != d.nu || s.q.size() != d.nx || s.r.size() != d.nu) return false;
    if (s.C.rows() != d.ng || s.C.cols() != d.nx || s.D.rows() != d.ng || s.D.cols() != d.nu) return false;
    if (s.lbu.size() != d.nbu || s.ubu.size() != d.nbu || s.mask_lbu.size() != d.nbu || s.mask_ubu.size() != d.nbu) return false;
    if (s.lbx.size() != d.nbx || s.ubx.size() != d.nbx || s.mask_lbx.size() != d.nbx || s.mask_ubx.size() != d.nbx) return false;
    if (s.lg.size() != d.ng || s.ug.size() != d.ng || s.mask_lg.size() != d.ng || s.mask_ug.size() != d.ng) return false;
    if (s.Zl.size() != d.ns || s.Zu.size() != d.ns || s.zl.size() != d.ns || s.zu.size() != d.ns) return false;
    if (static_cast<int>(s.idxbu.size()) != d.nbu || static_cast<int>(s.idxbx.size()) != d.nbx ||
        static_cast<int>(s.idxs.size()) != d.ns) return false;
    for (int i : s.idxbu) if (i < 0 || i >= d.nu) return false;
    for (int i : s.idxbx) if (i < 0 || i >= d.nx) return false;
    for (int i : s.idxs) if (i < 0 || i >= d.nbu + d.nbx + d.ng) return false;
  }
  return true;
}

bool dataValid(const OcpQp& qp) {
  if (!qp.x0().allFinite()) return false;
  for (int k = 0; k <= qp.horizon(); ++k) {
    const StageQp& s = qp.stage(k);
    if (!(s.A.allFinite() && s.B.allFinite() && s.b.allFinite() && s.Q.allFinite() && s.S.allFinite() &&
          s.R.allFinite() && s.q.allFinite() && s.r.allFinite() && s.C.allFinite() && s.D.allFinite() &&
          s.lbu.allFinite() && s.ubu.allFinite() && s.lbx.allFinite() && s.ubx.allFinite() && s.lg.allFinite() &&
          s.ug.allFinite() && s.Zl.allFinite() && s.Zu.allFinite() && s.zl.allFinite() && s.zu.allFinite()))
      return false;
    if (!(validMask(s.mask_lbu) && validMask(s.mask_ubu) && validMask(s.mask_lbx) && validMask(s.mask_ubx) &&
          validMask(s.mask_lg) && validMask(s.mask_ug)))
      return false;
    if (!(boundsOrdered(s.lbu, s.ubu, s.mask_lbu, s.mask_ubu) && boundsOrdered(s.lbx, s.ubx, s.mask_lbx, s.mask_ubx) &&
          boundsOrdered(s.lg, s.ug, s.mask_lg, s.mask_ug)))
      return false;
    // Soft-row penalties must be non-negative (otherwise the slack problem is unbounded).
    if ((s.Zl.array() < 0).any() || (s.Zu.array() < 0).any() || (s.zl.array() < 0).any() || (s.zu.array() < 0).any())
      return false;
  }
  return true;
}

}  // namespace

const char* toString(QpStatus status) {
  switch (status) {
    case QpStatus::Success: return "Success";
    case QpStatus::MaxIterations: return "MaxIterations";
    case QpStatus::MinStep: return "MinStep";
    case QpStatus::NaNSolution: return "NaNSolution";
    case QpStatus::InconsistentEquality: return "InconsistentEquality";
    case QpStatus::InvalidInput: return "InvalidInput";
    case QpStatus::DimensionMismatch: return "DimensionMismatch";
  }
  return "Unknown";
}

struct HpipmOcpSolver::Impl {
  std::vector<StageDims> dims;
  HpipmMode mode;
  int iteration_cap;
  int N = 0;
  // HPIPM dimensions: identical to dims except nx[0] = 0 (x0 eliminated).
  std::vector<int> nx, nu, nbx, nbu, ng, ns;
  std::vector<char> dim_mem, qp_mem, sol_mem, arg_mem, ws_mem;
  d_ocp_qp_dim dim{};
  d_ocp_qp qp{};
  d_ocp_qp_sol sol{};
  d_ocp_qp_ipm_arg arg{};
  d_ocp_qp_ipm_ws ws{};
  double default_mu0 = 0.0, default_reg_prim = 0.0;
  // Stage-0 elimination scratch and zero slack lower bounds.
  Eigen::VectorXd b0, r0, lg0, ug0;
  std::vector<Eigen::VectorXd> zeros_ns;
};

HpipmOcpSolver::HpipmOcpSolver(const std::vector<StageDims>& dims, HpipmMode mode, int iteration_cap)
    : impl_(std::make_unique<Impl>()) {
  Impl& m = *impl_;
  if (dims.size() < 2) throw std::invalid_argument("HpipmOcpSolver: horizon must be >= 1");
  if (dims[0].nbx != 0) throw std::invalid_argument("HpipmOcpSolver: stage 0 must have nbx == 0 (x0 is eliminated)");
  if (dims.back().nu != 0) throw std::invalid_argument("HpipmOcpSolver: terminal stage must have nu == 0");
  if (iteration_cap < 1) throw std::invalid_argument("HpipmOcpSolver: iteration_cap must be >= 1");
  m.dims = dims;
  m.mode = mode;
  m.iteration_cap = iteration_cap;
  m.N = static_cast<int>(dims.size()) - 1;
  for (const StageDims& d : dims) {
    m.nx.push_back(d.nx); m.nu.push_back(d.nu); m.nbx.push_back(d.nbx);
    m.nbu.push_back(d.nbu); m.ng.push_back(d.ng); m.ns.push_back(d.ns);
    m.zeros_ns.push_back(Eigen::VectorXd::Zero(d.ns));
  }
  m.nx[0] = 0;

  m.dim_mem.resize(d_ocp_qp_dim_memsize(m.N));
  d_ocp_qp_dim_create(m.N, &m.dim, m.dim_mem.data());
  d_ocp_qp_dim_set_all(m.nx.data(), m.nu.data(), m.nbx.data(), m.nbu.data(), m.ng.data(), m.ns.data(), &m.dim);

  m.qp_mem.resize(d_ocp_qp_memsize(&m.dim));
  d_ocp_qp_create(&m.dim, &m.qp, m.qp_mem.data());
  m.sol_mem.resize(d_ocp_qp_sol_memsize(&m.dim));
  d_ocp_qp_sol_create(&m.dim, &m.sol, m.sol_mem.data());

  m.arg_mem.resize(d_ocp_qp_ipm_arg_memsize(&m.dim));
  d_ocp_qp_ipm_arg_create(&m.dim, &m.arg, m.arg_mem.data());
  d_ocp_qp_ipm_arg_set_default(toHpipm(mode), &m.arg);
  int cap = iteration_cap;
  d_ocp_qp_ipm_arg_set_iter_max(&cap, &m.arg);  // also raises stat_max to the cap (workspace size)
  m.default_mu0 = m.arg.mu0;
  m.default_reg_prim = m.arg.reg_prim;
  m.ws_mem.resize(d_ocp_qp_ipm_ws_memsize(&m.dim, &m.arg));
  d_ocp_qp_ipm_ws_create(&m.dim, &m.arg, &m.ws, m.ws_mem.data());

  m.b0 = Eigen::VectorXd::Zero(dims.size() > 1 ? dims[1].nx : 0);
  m.r0 = Eigen::VectorXd::Zero(dims[0].nu);
  m.lg0 = Eigen::VectorXd::Zero(dims[0].ng);
  m.ug0 = Eigen::VectorXd::Zero(dims[0].ng);
}

HpipmOcpSolver::~HpipmOcpSolver() = default;

HpipmMode HpipmOcpSolver::mode() const { return impl_->mode; }
int HpipmOcpSolver::iterationCap() const { return impl_->iteration_cap; }

QpSolveInfo HpipmOcpSolver::solve(const OcpQp& qp, OcpQpSolution& out, const HpipmSettings& settings) {
  Impl& m = *impl_;
  QpSolveInfo info;
  const auto t_pack = Clock::now();

  if (!structureMatches(qp, m.dims)) {
    info.status = QpStatus::DimensionMismatch;
    return info;
  }
  if (!dataValid(qp) || settings.iter_max < 1 || settings.iter_max > m.iteration_cap) {
    info.status = QpStatus::InvalidInput;
    return info;
  }

  // ---- pack (x0 eliminated at stage 0) --------------------------------------------------------
  const Eigen::VectorXd& x0 = qp.x0();
  for (int k = 0; k <= m.N; ++k) {
    const StageQp& s = qp.stage(k);
    const StageDims& d = m.dims[static_cast<std::size_t>(k)];
    if (k < m.N) {
      if (k == 0) {
        m.b0.noalias() = s.A * x0;
        m.b0 += s.b;
        d_ocp_qp_set_b(0, m.b0.data(), &m.qp);
      } else {
        d_ocp_qp_set_A(k, ptr(s.A), &m.qp);
        d_ocp_qp_set_b(k, ptr(s.b), &m.qp);
      }
      if (d.nu > 0) d_ocp_qp_set_B(k, ptr(s.B), &m.qp);
    }
    if (d.nu > 0) {
      d_ocp_qp_set_R(k, ptr(s.R), &m.qp);
      if (k == 0) {
        m.r0.noalias() = s.S * x0;
        m.r0 += s.r;
        d_ocp_qp_set_r(0, m.r0.data(), &m.qp);
      } else {
        d_ocp_qp_set_r(k, ptr(s.r), &m.qp);
      }
    }
    if (k > 0) {
      d_ocp_qp_set_Q(k, ptr(s.Q), &m.qp);
      d_ocp_qp_set_q(k, ptr(s.q), &m.qp);
      if (d.nu > 0) d_ocp_qp_set_S(k, ptr(s.S), &m.qp);
    }
    if (d.nbu > 0) {
      d_ocp_qp_set_idxbu(k, ptr(s.idxbu), &m.qp);
      d_ocp_qp_set_lbu(k, ptr(s.lbu), &m.qp);
      d_ocp_qp_set_ubu(k, ptr(s.ubu), &m.qp);
      d_ocp_qp_set_lbu_mask(k, ptr(s.mask_lbu), &m.qp);
      d_ocp_qp_set_ubu_mask(k, ptr(s.mask_ubu), &m.qp);
    }
    if (d.nbx > 0) {  // never at k = 0
      d_ocp_qp_set_idxbx(k, ptr(s.idxbx), &m.qp);
      d_ocp_qp_set_lbx(k, ptr(s.lbx), &m.qp);
      d_ocp_qp_set_ubx(k, ptr(s.ubx), &m.qp);
      d_ocp_qp_set_lbx_mask(k, ptr(s.mask_lbx), &m.qp);
      d_ocp_qp_set_ubx_mask(k, ptr(s.mask_ubx), &m.qp);
    }
    if (d.ng > 0) {
      if (d.nu > 0) d_ocp_qp_set_D(k, ptr(s.D), &m.qp);
      if (k == 0) {
        m.lg0.noalias() = s.lg - s.C * x0;
        m.ug0.noalias() = s.ug - s.C * x0;
        d_ocp_qp_set_lg(0, m.lg0.data(), &m.qp);
        d_ocp_qp_set_ug(0, m.ug0.data(), &m.qp);
      } else {
        d_ocp_qp_set_C(k, ptr(s.C), &m.qp);
        d_ocp_qp_set_lg(k, ptr(s.lg), &m.qp);
        d_ocp_qp_set_ug(k, ptr(s.ug), &m.qp);
      }
      d_ocp_qp_set_lg_mask(k, ptr(s.mask_lg), &m.qp);
      d_ocp_qp_set_ug_mask(k, ptr(s.mask_ug), &m.qp);
    }
    if (d.ns > 0) {
      d_ocp_qp_set_idxs(k, ptr(s.idxs), &m.qp);
      d_ocp_qp_set_Zl(k, ptr(s.Zl), &m.qp);
      d_ocp_qp_set_Zu(k, ptr(s.Zu), &m.qp);
      d_ocp_qp_set_zl(k, ptr(s.zl), &m.qp);
      d_ocp_qp_set_zu(k, ptr(s.zu), &m.qp);
      d_ocp_qp_set_lls(k, m.zeros_ns[static_cast<std::size_t>(k)].data(), &m.qp);
      d_ocp_qp_set_lus(k, m.zeros_ns[static_cast<std::size_t>(k)].data(), &m.qp);
    }
  }

  // ---- solver options ------------------------------------------------------------------------
  int iter_max = settings.iter_max;
  double tol_stat = settings.tol_stat, tol_eq = settings.tol_eq, tol_ineq = settings.tol_ineq,
         tol_comp = settings.tol_comp;
  double mu0 = settings.mu0 > 0.0 ? settings.mu0 : m.default_mu0;
  double reg_prim = settings.reg_prim >= 0.0 ? settings.reg_prim : m.default_reg_prim;
  int warm = settings.warm_start == WarmStart::None ? 0 : (settings.warm_start == WarmStart::Primal ? 1 : 2);
  d_ocp_qp_ipm_arg_set_iter_max(&iter_max, &m.arg);
  d_ocp_qp_ipm_arg_set_tol_stat(&tol_stat, &m.arg);
  d_ocp_qp_ipm_arg_set_tol_eq(&tol_eq, &m.arg);
  d_ocp_qp_ipm_arg_set_tol_ineq(&tol_ineq, &m.arg);
  d_ocp_qp_ipm_arg_set_tol_comp(&tol_comp, &m.arg);
  d_ocp_qp_ipm_arg_set_mu0(&mu0, &m.arg);
  d_ocp_qp_ipm_arg_set_reg_prim(&reg_prim, &m.arg);
  d_ocp_qp_ipm_arg_set_warm_start(&warm, &m.arg);

  // ---- warm start ----------------------------------------------------------------------------
  if (warm >= 1) {
    for (int k = 0; k <= m.N; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      const StageDims& d = m.dims[ks];
      if (d.nu > 0) d_ocp_qp_sol_set_u(k, out.u[ks].data(), &m.sol);
      if (k > 0) d_ocp_qp_sol_set_x(k, out.x[ks].data(), &m.sol);
      if (d.ns > 0) {
        d_ocp_qp_sol_set_sl(k, out.sl[ks].data(), &m.sol);
        d_ocp_qp_sol_set_su(k, out.su[ks].data(), &m.sol);
      }
    }
  }
  if (warm == 2) {
    for (int k = 0; k <= m.N; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      const StageDims& d = m.dims[ks];
      const StageQp& s = qp.stage(k);
      if (k < m.N) d_ocp_qp_sol_set_pi(k, out.pi[ks].data(), &m.sol);
      if (d.nbu > 0) { d_ocp_qp_sol_set_lam_lbu(k, out.lam_lbu[ks].data(), &m.sol); d_ocp_qp_sol_set_lam_ubu(k, out.lam_ubu[ks].data(), &m.sol); }
      if (d.nbx > 0) { d_ocp_qp_sol_set_lam_lbx(k, out.lam_lbx[ks].data(), &m.sol); d_ocp_qp_sol_set_lam_ubx(k, out.lam_ubx[ks].data(), &m.sol); }
      if (d.ng > 0) { d_ocp_qp_sol_set_lam_lg(k, out.lam_lg[ks].data(), &m.sol); d_ocp_qp_sol_set_lam_ug(k, out.lam_ug[ks].data(), &m.sol); }
      if (d.ns > 0) { d_ocp_qp_sol_set_lam_ls(k, out.lam_ls[ks].data(), &m.sol); d_ocp_qp_sol_set_lam_us(k, out.lam_us[ks].data(), &m.sol); }
      // Constraint slacks t consistent with the primal guess (HPIPM layout per stage:
      // [t_lb(nb) t_lg(ng) t_ub(nb) t_ug(ng) t_ls(ns) t_us(ns)], nb = nbu + nbx with u-bounds first).
      const int nb = d.nbu + d.nbx;
      blasfeo_dvec* t = m.sol.t + k;
      const Eigen::VectorXd& u = out.u[ks];
      const Eigen::VectorXd& x = k == 0 ? x0 : out.x[ks];
      for (int row = 0; row < nb + d.ng; ++row) {
        double v, lb, ub;
        if (row < d.nbu) { v = u(s.idxbu[static_cast<std::size_t>(row)]); lb = s.lbu(row); ub = s.ubu(row); }
        else if (row < nb) { const int i = row - d.nbu; v = x(s.idxbx[static_cast<std::size_t>(i)]); lb = s.lbx(i); ub = s.ubx(i); }
        else { const int i = row - nb; v = s.C.row(i).dot(x) + s.D.row(i).dot(u); lb = s.lg(i); ub = s.ug(i); }
        double sl = 0.0, su = 0.0;
        for (int j = 0; j < d.ns; ++j)
          if (s.idxs[static_cast<std::size_t>(j)] == row) { sl = out.sl[ks](j); su = out.su[ks](j); }
        const int lo = row < nb ? row : nb + (row - nb);                // t_lb or t_lg
        const int hi = row < nb ? nb + d.ng + row : 2 * nb + d.ng + (row - nb);  // t_ub or t_ug
        blasfeo_dvecin1(v + sl - lb, t, lo);
        blasfeo_dvecin1(ub + su - v, t, hi);
      }
      for (int j = 0; j < d.ns; ++j) {
        blasfeo_dvecin1(out.sl[ks](j), t, 2 * nb + 2 * d.ng + j);
        blasfeo_dvecin1(out.su[ks](j), t, 2 * nb + 2 * d.ng + d.ns + j);
      }
    }
  }
  info.pack_us = usSince(t_pack);

  // ---- solve ---------------------------------------------------------------------------------
  const auto t_solve = Clock::now();
  d_ocp_qp_ipm_solve(&m.qp, &m.sol, &m.arg, &m.ws);
  info.solve_us = usSince(t_solve);
  int status = -1;
  d_ocp_qp_ipm_get_status(&m.ws, &status);
  d_ocp_qp_ipm_get_iter(&m.ws, &info.iterations);
  d_ocp_qp_ipm_get_max_res_stat(&m.ws, &info.res_stat);
  d_ocp_qp_ipm_get_max_res_eq(&m.ws, &info.res_eq);
  d_ocp_qp_ipm_get_max_res_ineq(&m.ws, &info.res_ineq);
  d_ocp_qp_ipm_get_max_res_comp(&m.ws, &info.res_comp);
  switch (status) {
    case SUCCESS: info.status = QpStatus::Success; break;
    case MAX_ITER: info.status = QpStatus::MaxIterations; break;
    case MIN_STEP: info.status = QpStatus::MinStep; break;
    case NAN_SOL: info.status = QpStatus::NaNSolution; break;
    case INCONS_EQ: info.status = QpStatus::InconsistentEquality; break;
    default: info.status = QpStatus::NaNSolution; break;
  }

  // ---- unpack --------------------------------------------------------------------------------
  const auto t_unpack = Clock::now();
  for (int k = 0; k <= m.N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const StageDims& d = m.dims[ks];
    if (k == 0) out.x[0] = x0;
    else d_ocp_qp_sol_get_x(k, &m.sol, out.x[ks].data());
    if (d.nu > 0) d_ocp_qp_sol_get_u(k, &m.sol, out.u[ks].data());
    if (k < m.N) d_ocp_qp_sol_get_pi(k, &m.sol, out.pi[ks].data());
    if (d.nbu > 0) { d_ocp_qp_sol_get_lam_lbu(k, &m.sol, out.lam_lbu[ks].data()); d_ocp_qp_sol_get_lam_ubu(k, &m.sol, out.lam_ubu[ks].data()); }
    if (d.nbx > 0) { d_ocp_qp_sol_get_lam_lbx(k, &m.sol, out.lam_lbx[ks].data()); d_ocp_qp_sol_get_lam_ubx(k, &m.sol, out.lam_ubx[ks].data()); }
    if (d.ng > 0) { d_ocp_qp_sol_get_lam_lg(k, &m.sol, out.lam_lg[ks].data()); d_ocp_qp_sol_get_lam_ug(k, &m.sol, out.lam_ug[ks].data()); }
    if (d.ns > 0) {
      d_ocp_qp_sol_get_sl(k, &m.sol, out.sl[ks].data());
      d_ocp_qp_sol_get_su(k, &m.sol, out.su[ks].data());
      d_ocp_qp_sol_get_lam_ls(k, &m.sol, out.lam_ls[ks].data());
      d_ocp_qp_sol_get_lam_us(k, &m.sol, out.lam_us[ks].data());
    }
  }
  info.unpack_us = usSince(t_unpack);
  return info;
}

void HpipmOcpSolver::riccatiGain(int stage, Eigen::MatrixXd& K) const {
  const Impl& m = *impl_;
  if (stage < 1 || stage >= m.N) throw std::out_of_range("riccatiGain: stage must be in [1, N-1]");
  const StageDims& d = m.dims[static_cast<std::size_t>(stage)];
  K.resize(d.nu, d.nx);
  d_ocp_qp_ipm_get_ric_K(const_cast<d_ocp_qp*>(&m.qp), const_cast<d_ocp_qp_ipm_arg*>(&m.arg),
                         const_cast<d_ocp_qp_ipm_ws*>(&m.ws), stage, K.data());
}

void HpipmOcpSolver::riccatiCostToGo(int stage, Eigen::MatrixXd& P) const {
  const Impl& m = *impl_;
  if (stage < 1 || stage > m.N) throw std::out_of_range("riccatiCostToGo: stage must be in [1, N]");
  const StageDims& d = m.dims[static_cast<std::size_t>(stage)];
  P.resize(d.nx, d.nx);
  d_ocp_qp_ipm_get_ric_P(const_cast<d_ocp_qp*>(&m.qp), const_cast<d_ocp_qp_ipm_arg*>(&m.arg),
                         const_cast<d_ocp_qp_ipm_ws*>(&m.ws), stage, P.data());
}

}  // namespace hc::qp
