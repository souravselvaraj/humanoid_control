#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"

#include <blasfeo_d_aux.h>
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>

#include <algorithm>
#include <chrono>
#include <cmath>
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
double* ptr(const double* p) { return const_cast<double*>(p); }
int* ptr(const int* p) { return const_cast<int*>(p); }

bool finite(const double* p, int n) {
  for (int i = 0; i < n; ++i)
    if (!std::isfinite(p[i])) return false;
  return true;
}

bool validMask(const double* m, int n) {
  for (int i = 0; i < n; ++i)
    if (m[i] != 0.0 && m[i] != 1.0) return false;
  return true;
}

// Active two-sided rows must have lb <= ub; values of inactive sides are ignored but must be finite.
bool boundsOrdered(const double* lb, const double* ub, const double* mlb, const double* mub, int n) {
  for (int i = 0; i < n; ++i)
    if (mlb[i] != 0.0 && mub[i] != 0.0 && lb[i] > ub[i]) return false;
  return true;
}

bool nonNegative(const double* p, int n) {
  for (int i = 0; i < n; ++i)
    if (p[i] < 0.0) return false;
  return true;
}

// Cheap per-solve structural check of an OcpQp against fixed dimensions (no allocation). The detailed
// message is produced by OcpQp::validateStructure() only on failure.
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
  }
  return true;
}

// Index ranges and the fixed state dimensions of views (no allocation).
bool viewStructureValid(const std::vector<ocp::StageView>& v, const std::vector<StageDims>& capacity) {
  const int N = static_cast<int>(capacity.size()) - 1;
  if (static_cast<int>(v.size()) != N + 1) return false;
  for (int k = 0; k <= N; ++k) {
    const ocp::StageView& s = v[static_cast<std::size_t>(k)];
    const StageDims& d = s.dims;
    if (d.nx != capacity[static_cast<std::size_t>(k)].nx) return false;
    if (s.nx_next != (k < N ? capacity[static_cast<std::size_t>(k + 1)].nx : 0)) return false;
    if (d.nu < 0 || d.nbu < 0 || d.nbx < 0 || d.ng < 0 || d.ns < 0) return false;
    if (d.nbu > d.nu || d.nbx > d.nx || d.ns > d.nbu + d.nbx + d.ng) return false;
    if ((k == 0 && d.nbx != 0) || (k == N && d.nu != 0)) return false;
    auto missing = [](const void* p, int n) { return n > 0 && p == nullptr; };
    if (missing(s.A, s.nx_next * d.nx) || missing(s.B, s.nx_next * d.nu) || missing(s.b, s.nx_next) ||
        missing(s.Q, d.nx * d.nx) || missing(s.S, d.nu * d.nx) || missing(s.R, d.nu * d.nu) || missing(s.q, d.nx) ||
        missing(s.r, d.nu) || missing(s.idxbu, d.nbu) || missing(s.lbu, d.nbu) || missing(s.ubu, d.nbu) ||
        missing(s.mask_lbu, d.nbu) || missing(s.mask_ubu, d.nbu) || missing(s.idxbx, d.nbx) ||
        missing(s.lbx, d.nbx) || missing(s.ubx, d.nbx) || missing(s.mask_lbx, d.nbx) || missing(s.mask_ubx, d.nbx) ||
        missing(s.C, d.ng * d.nx) || missing(s.D, d.ng * d.nu) || missing(s.lg, d.ng) || missing(s.ug, d.ng) ||
        missing(s.mask_lg, d.ng) || missing(s.mask_ug, d.ng) || missing(s.idxs, d.ns) || missing(s.Zl, d.ns) ||
        missing(s.Zu, d.ns) || missing(s.zl, d.ns) || missing(s.zu, d.ns))
      return false;
    for (int i = 0; i < d.nbu; ++i) if (s.idxbu[i] < 0 || s.idxbu[i] >= d.nu) return false;
    for (int i = 0; i < d.nbx; ++i) if (s.idxbx[i] < 0 || s.idxbx[i] >= d.nx) return false;
    for (int i = 0; i < d.ns; ++i) if (s.idxs[i] < 0 || s.idxs[i] >= d.nbu + d.nbx + d.ng) return false;
  }
  return true;
}

bool viewDataValid(const ocp::StageView& s) {
  const StageDims& d = s.dims;
  if (!(finite(s.A, s.nx_next * d.nx) && finite(s.B, s.nx_next * d.nu) && finite(s.b, s.nx_next) &&
        finite(s.Q, d.nx * d.nx) && finite(s.S, d.nu * d.nx) && finite(s.R, d.nu * d.nu) && finite(s.q, d.nx) &&
        finite(s.r, d.nu) && finite(s.C, d.ng * d.nx) && finite(s.D, d.ng * d.nu) && finite(s.lbu, d.nbu) &&
        finite(s.ubu, d.nbu) && finite(s.lbx, d.nbx) && finite(s.ubx, d.nbx) && finite(s.lg, d.ng) &&
        finite(s.ug, d.ng) && finite(s.Zl, d.ns) && finite(s.Zu, d.ns) && finite(s.zl, d.ns) && finite(s.zu, d.ns)))
    return false;
  if (!(validMask(s.mask_lbu, d.nbu) && validMask(s.mask_ubu, d.nbu) && validMask(s.mask_lbx, d.nbx) &&
        validMask(s.mask_ubx, d.nbx) && validMask(s.mask_lg, d.ng) && validMask(s.mask_ug, d.ng)))
    return false;
  if (!(boundsOrdered(s.lbu, s.ubu, s.mask_lbu, s.mask_ubu, d.nbu) &&
        boundsOrdered(s.lbx, s.ubx, s.mask_lbx, s.mask_ubx, d.nbx) &&
        boundsOrdered(s.lg, s.ug, s.mask_lg, s.mask_ug, d.ng)))
    return false;
  // Soft-row penalties must be non-negative (otherwise the slack problem is unbounded).
  return nonNegative(s.Zl, d.ns) && nonNegative(s.Zu, d.ns) && nonNegative(s.zl, d.ns) && nonNegative(s.zu, d.ns);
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
  std::vector<StageDims> capacity;  // construction dimensions (the OcpQp entry point requires these)
  HpipmMode mode;
  int iteration_cap;
  int N = 0;
  // Current HPIPM dimensions (nx[0] = 0: x0 eliminated) and the stage dimensions they came from.
  std::vector<int> nx, nu, nbx, nbu, ng, ns;
  std::vector<StageDims> current;
  std::vector<char> dim_mem, qp_mem, sol_mem, arg_mem, ws_mem;
  d_ocp_qp_dim dim{};
  d_ocp_qp qp{};
  d_ocp_qp_sol sol{};
  d_ocp_qp_ipm_arg arg{};
  d_ocp_qp_ipm_ws ws{};
  double default_mu0 = 0.0, default_reg_prim = 0.0;
  // Stage-0 elimination scratch, zero slack lower bounds (capacity sizes).
  Eigen::VectorXd b0, r0, lg0, ug0, zeros;
  // Views of the OcpQp entry point (preallocated).
  std::vector<ocp::StageView> views;
  std::vector<ocp::SolutionView> sol_views;

  bool sameDims(const std::vector<ocp::StageView>& v) const {
    for (std::size_t k = 0; k < v.size(); ++k) {
      const StageDims& a = v[k].dims;
      const StageDims& b = current[k];
      if (a.nu != b.nu || a.nbu != b.nbu || a.nbx != b.nbx || a.ng != b.ng || a.ns != b.ns) return false;
    }
    return true;
  }
  // Re-creates dim/qp/sol/ws for new dimensions in the existing memory. Returns false (and leaves the
  // previous structures untouched) if the new dimensions need more memory than was allocated.
  bool recreate(const std::vector<ocp::StageView>& v) {
    for (std::size_t k = 0; k < v.size(); ++k) {
      const StageDims& d = v[k].dims;
      nu[k] = d.nu; nbx[k] = d.nbx; nbu[k] = d.nbu; ng[k] = d.ng; ns[k] = d.ns;
    }
    // Set the new dimensions, query the memory they need (HPIPM memsize is monotone in every
    // dimension), and roll back to the previous dimensions if it exceeds the construction-time memory.
    d_ocp_qp_dim_set_all(nx.data(), nu.data(), nbx.data(), nbu.data(), ng.data(), ns.data(), &dim);
    const bool fits = d_ocp_qp_memsize(&dim) <= qp_mem.size() && d_ocp_qp_sol_memsize(&dim) <= sol_mem.size() &&
                      d_ocp_qp_ipm_ws_memsize(&dim, &arg) <= ws_mem.size();
    if (!fits) {
      for (std::size_t k = 0; k < current.size(); ++k) {
        const StageDims& d = current[k];
        nu[k] = d.nu; nbx[k] = d.nbx; nbu[k] = d.nbu; ng[k] = d.ng; ns[k] = d.ns;
      }
      d_ocp_qp_dim_set_all(nx.data(), nu.data(), nbx.data(), nbu.data(), ng.data(), ns.data(), &dim);
      return false;
    }
    d_ocp_qp_create(&dim, &qp, qp_mem.data());
    d_ocp_qp_sol_create(&dim, &sol, sol_mem.data());
    d_ocp_qp_ipm_ws_create(&dim, &arg, &ws, ws_mem.data());
    for (std::size_t k = 0; k < v.size(); ++k) current[k] = v[k].dims;
    return true;
  }
};

HpipmOcpSolver::HpipmOcpSolver(const std::vector<StageDims>& dims, HpipmMode mode, int iteration_cap)
    : impl_(std::make_unique<Impl>()) {
  Impl& m = *impl_;
  if (dims.size() < 2) throw std::invalid_argument("HpipmOcpSolver: horizon must be >= 1");
  if (dims[0].nbx != 0) throw std::invalid_argument("HpipmOcpSolver: stage 0 must have nbx == 0 (x0 is eliminated)");
  if (dims.back().nu != 0) throw std::invalid_argument("HpipmOcpSolver: terminal stage must have nu == 0");
  if (iteration_cap < 1) throw std::invalid_argument("HpipmOcpSolver: iteration_cap must be >= 1");
  m.capacity = dims;
  m.current = dims;
  m.mode = mode;
  m.iteration_cap = iteration_cap;
  m.N = static_cast<int>(dims.size()) - 1;
  int max_nu = 0, max_ns = 0;
  for (const StageDims& d : dims) {
    m.nx.push_back(d.nx); m.nu.push_back(d.nu); m.nbx.push_back(d.nbx);
    m.nbu.push_back(d.nbu); m.ng.push_back(d.ng); m.ns.push_back(d.ns);
    max_ns = std::max(max_ns, d.ns);
    max_nu = std::max(max_nu, d.nu);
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

  m.b0 = Eigen::VectorXd::Zero(dims[1].nx);
  m.r0 = Eigen::VectorXd::Zero(dims[0].nu);
  m.lg0 = Eigen::VectorXd::Zero(dims[0].ng + dims[0].nbu);  // reduced QPs may turn input boxes into rows
  m.ug0 = Eigen::VectorXd::Zero(dims[0].ng + dims[0].nbu);
  m.zeros = Eigen::VectorXd::Zero(max_ns);
  m.views.resize(dims.size());
  m.sol_views.resize(dims.size());
}

HpipmOcpSolver::~HpipmOcpSolver() = default;

HpipmMode HpipmOcpSolver::mode() const { return impl_->mode; }
int HpipmOcpSolver::iterationCap() const { return impl_->iteration_cap; }

QpSolveInfo HpipmOcpSolver::solve(const OcpQp& qp, OcpQpSolution& out, const HpipmSettings& settings) {
  Impl& m = *impl_;
  if (!structureMatches(qp, m.capacity) || static_cast<int>(out.x.size()) != m.N + 1) {
    QpSolveInfo info;
    info.status = QpStatus::DimensionMismatch;
    return info;
  }
  for (int k = 0; k <= m.N; ++k) {
    m.views[static_cast<std::size_t>(k)] = ocp::makeStageView(qp, k);
    m.sol_views[static_cast<std::size_t>(k)] = ocp::makeSolutionView(out, k);
  }
  return solve(m.views, qp.x0(), m.sol_views, settings);
}

QpSolveInfo HpipmOcpSolver::solve(const std::vector<ocp::StageView>& stages, const Eigen::VectorXd& x0,
                                  const std::vector<ocp::SolutionView>& out, const HpipmSettings& settings) {
  Impl& m = *impl_;
  QpSolveInfo info;
  const auto t_pack = Clock::now();

  if (!viewStructureValid(stages, m.capacity) || static_cast<int>(out.size()) != m.N + 1 ||
      x0.size() != m.capacity[0].nx || stages[0].dims.ng > m.lg0.size() || stages[0].dims.nu > m.r0.size()) {
    info.status = QpStatus::DimensionMismatch;
    return info;
  }
  bool data_ok = x0.allFinite() && settings.iter_max >= 1 && settings.iter_max <= m.iteration_cap;
  for (int k = 0; data_ok && k <= m.N; ++k) data_ok = viewDataValid(stages[static_cast<std::size_t>(k)]);
  if (!data_ok) {
    info.status = QpStatus::InvalidInput;
    return info;
  }
  if (!m.sameDims(stages)) {
    const auto t_re = Clock::now();
    if (!m.recreate(stages)) {
      info.status = QpStatus::DimensionMismatch;
      return info;
    }
    info.recreated = true;
    info.recreate_us = usSince(t_re);
  }

  // ---- pack (x0 eliminated at stage 0) --------------------------------------------------------
  using CMap = Eigen::Map<const Eigen::MatrixXd>;
  using CVec = Eigen::Map<const Eigen::VectorXd>;
  for (int k = 0; k <= m.N; ++k) {
    const ocp::StageView& s = stages[static_cast<std::size_t>(k)];
    const StageDims& d = s.dims;
    if (k < m.N) {
      if (k == 0) {
        m.b0.noalias() = CMap(s.A, s.nx_next, d.nx) * x0;
        m.b0 += CVec(s.b, s.nx_next);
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
        auto r0 = m.r0.head(d.nu);
        r0.noalias() = CMap(s.S, d.nu, d.nx) * x0;
        r0 += CVec(s.r, d.nu);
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
        auto lg0 = m.lg0.head(d.ng);
        auto ug0 = m.ug0.head(d.ng);
        lg0.noalias() = CVec(s.lg, d.ng) - CMap(s.C, d.ng, d.nx) * x0;
        ug0.noalias() = CVec(s.ug, d.ng) - CMap(s.C, d.ng, d.nx) * x0;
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
      d_ocp_qp_set_lls(k, m.zeros.data(), &m.qp);
      d_ocp_qp_set_lus(k, m.zeros.data(), &m.qp);
    }
  }

  // ---- solver options ------------------------------------------------------------------------
  int iter_max = settings.iter_max;
  double tol_stat = settings.tol_stat, tol_eq = settings.tol_eq, tol_ineq = settings.tol_ineq,
         tol_comp = settings.tol_comp;
  double mu0 = settings.mu0 > 0.0 ? settings.mu0 : m.default_mu0;
  double reg_prim = settings.reg_prim >= 0.0 ? settings.reg_prim : m.default_reg_prim;
  const bool central = settings.warm_start == WarmStart::CentralPath;
  int warm = settings.warm_start == WarmStart::None ? 0 : (settings.warm_start == WarmStart::Primal ? 1 : (central ? 3 : 2));
  if (central) {  // the pairs below are strictly positive: the floors only guard against underflow
    double floor = 1e-12;
    d_ocp_qp_ipm_arg_set_lam0_min(&floor, &m.arg);
    d_ocp_qp_ipm_arg_set_t0_min(&floor, &m.arg);
  }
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
      const ocp::SolutionView& o = out[static_cast<std::size_t>(k)];
      const StageDims& d = stages[static_cast<std::size_t>(k)].dims;
      if (d.nu > 0) d_ocp_qp_sol_set_u(k, o.u, &m.sol);
      if (k > 0) d_ocp_qp_sol_set_x(k, o.x, &m.sol);
      if (d.ns > 0) {
        d_ocp_qp_sol_set_sl(k, o.sl, &m.sol);
        d_ocp_qp_sol_set_su(k, o.su, &m.sol);
      }
    }
  }
  if (warm >= 2) {
    for (int k = 0; k <= m.N; ++k) {
      const ocp::SolutionView& o = out[static_cast<std::size_t>(k)];
      const ocp::StageView& s = stages[static_cast<std::size_t>(k)];
      const StageDims& d = s.dims;
      if (k < m.N) d_ocp_qp_sol_set_pi(k, o.pi, &m.sol);
      if (d.nbu > 0) { d_ocp_qp_sol_set_lam_lbu(k, o.lam_lbu, &m.sol); d_ocp_qp_sol_set_lam_ubu(k, o.lam_ubu, &m.sol); }
      if (d.nbx > 0) { d_ocp_qp_sol_set_lam_lbx(k, o.lam_lbx, &m.sol); d_ocp_qp_sol_set_lam_ubx(k, o.lam_ubx, &m.sol); }
      if (d.ng > 0) { d_ocp_qp_sol_set_lam_lg(k, o.lam_lg, &m.sol); d_ocp_qp_sol_set_lam_ug(k, o.lam_ug, &m.sol); }
      if (d.ns > 0) { d_ocp_qp_sol_set_lam_ls(k, o.lam_ls, &m.sol); d_ocp_qp_sol_set_lam_us(k, o.lam_us, &m.sol); }
      // Constraint slacks t consistent with the primal guess (HPIPM layout per stage:
      // [t_lb(nb) t_lg(ng) t_ub(nb) t_ug(ng) t_ls(ns) t_us(ns)], nb = nbu + nbx with u-bounds first).
      const int nb = d.nbu + d.nbx;
      blasfeo_dvec* t = m.sol.t + k;
      const double* u = o.u;
      const double* x = k == 0 ? x0.data() : o.x;
      for (int row = 0; row < nb + d.ng; ++row) {
        double v, lb, ub;
        if (row < d.nbu) { v = u[s.idxbu[row]]; lb = s.lbu[row]; ub = s.ubu[row]; }
        else if (row < nb) { const int i = row - d.nbu; v = x[s.idxbx[i]]; lb = s.lbx[i]; ub = s.ubx[i]; }
        else {
          const int i = row - nb;
          v = 0.0;
          for (int j = 0; j < d.nx; ++j) v += s.C[i + j * d.ng] * x[j];
          for (int j = 0; j < d.nu; ++j) v += s.D[i + j * d.ng] * u[j];
          lb = s.lg[i]; ub = s.ug[i];
        }
        double sl = 0.0, su = 0.0;
        for (int j = 0; j < d.ns; ++j)
          if (s.idxs[j] == row) { sl = o.sl[j]; su = o.su[j]; }
        const int lo = row < nb ? row : nb + (row - nb);                          // t_lb or t_lg
        const int hi = row < nb ? nb + d.ng + row : 2 * nb + d.ng + (row - nb);  // t_ub or t_ug
        blasfeo_dvecin1(v + sl - lb, t, lo);
        blasfeo_dvecin1(ub + su - v, t, hi);
      }
      for (int j = 0; j < d.ns; ++j) {
        blasfeo_dvecin1(o.sl[j], t, 2 * nb + 2 * d.ng + j);
        blasfeo_dvecin1(o.su[j], t, 2 * nb + 2 * d.ng + d.ns + j);
      }
      if (central) {
        blasfeo_dvec* lam = m.sol.lam + k;
        const int nc = 2 * nb + 2 * d.ng + 2 * d.ns;
        const blasfeo_dvec* mask = m.qp.d_mask + k;
        for (int i = 0; i < nc; ++i) {
          if (blasfeo_dvecex1(const_cast<blasfeo_dvec*>(mask), i) == 0.0) {  // disregarded side: HPIPM masks it out
            blasfeo_dvecin1(1.0, t, i);
            blasfeo_dvecin1(settings.warm_mu, lam, i);
            continue;
          }
          const double diff = blasfeo_dvecex1(t, i) - std::max(0.0, blasfeo_dvecex1(lam, i));
          const double root = std::sqrt(diff * diff + 4.0 * settings.warm_mu);
          // The larger of the two from the formula, the other from t lambda = mu (no cancellation).
          const double big = 0.5 * (std::abs(diff) + root), small = settings.warm_mu / big;
          blasfeo_dvecin1(diff >= 0.0 ? big : small, t, i);
          blasfeo_dvecin1(diff >= 0.0 ? small : big, lam, i);
        }
      }
    }
  }
  info.pack_us = usSince(t_pack) - info.recreate_us;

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
    const ocp::SolutionView& o = out[static_cast<std::size_t>(k)];
    const StageDims& d = stages[static_cast<std::size_t>(k)].dims;
    if (k == 0) Eigen::Map<Eigen::VectorXd>(o.x, x0.size()) = x0;
    else d_ocp_qp_sol_get_x(k, &m.sol, o.x);
    if (d.nu > 0) d_ocp_qp_sol_get_u(k, &m.sol, o.u);
    if (k < m.N) d_ocp_qp_sol_get_pi(k, &m.sol, o.pi);
    if (d.nbu > 0) { d_ocp_qp_sol_get_lam_lbu(k, &m.sol, o.lam_lbu); d_ocp_qp_sol_get_lam_ubu(k, &m.sol, o.lam_ubu); }
    if (d.nbx > 0) { d_ocp_qp_sol_get_lam_lbx(k, &m.sol, o.lam_lbx); d_ocp_qp_sol_get_lam_ubx(k, &m.sol, o.lam_ubx); }
    if (d.ng > 0) { d_ocp_qp_sol_get_lam_lg(k, &m.sol, o.lam_lg); d_ocp_qp_sol_get_lam_ug(k, &m.sol, o.lam_ug); }
    if (d.ns > 0) {
      d_ocp_qp_sol_get_sl(k, &m.sol, o.sl);
      d_ocp_qp_sol_get_su(k, &m.sol, o.su);
      d_ocp_qp_sol_get_lam_ls(k, &m.sol, o.lam_ls);
      d_ocp_qp_sol_get_lam_us(k, &m.sol, o.lam_us);
    }
  }
  info.unpack_us = usSince(t_unpack);
  return info;
}

void HpipmOcpSolver::riccatiGain(int stage, Eigen::MatrixXd& K) const {
  const Impl& m = *impl_;
  if (stage < 1 || stage >= m.N) throw std::out_of_range("riccatiGain: stage must be in [1, N-1]");
  const StageDims& d = m.current[static_cast<std::size_t>(stage)];
  K.resize(d.nu, d.nx);
  d_ocp_qp_ipm_get_ric_K(const_cast<d_ocp_qp*>(&m.qp), const_cast<d_ocp_qp_ipm_arg*>(&m.arg),
                         const_cast<d_ocp_qp_ipm_ws*>(&m.ws), stage, K.data());
}

void HpipmOcpSolver::riccatiCostToGo(int stage, Eigen::MatrixXd& P) const {
  const Impl& m = *impl_;
  if (stage < 1 || stage > m.N) throw std::out_of_range("riccatiCostToGo: stage must be in [1, N]");
  const StageDims& d = m.current[static_cast<std::size_t>(stage)];
  P.resize(d.nx, d.nx);
  d_ocp_qp_ipm_get_ric_P(const_cast<d_ocp_qp*>(&m.qp), const_cast<d_ocp_qp_ipm_arg*>(&m.arg),
                         const_cast<d_ocp_qp_ipm_ws*>(&m.ws), stage, P.data());
}

}  // namespace hc::qp
