// M1 performance investigation (requested review): where does the SQP/QP time go, and how does it
// compare with what an OCS2-style SQP asks HPIPM to solve?
//
// Problem family: humanoid-shaped random structured QPs (tests/support/random_ocp_qp), nx = nu in
// {24, 35}, N in {25, 50}: boxes on all inputs and 12 states, 32 one-sided cone rows on 12 "wrench"
// inputs, 12 stance equality rows, alternating 5-stage contact schedule (masks).
//
// Part A (single QP solves, x0 perturbed per sample; acceptance = HPIPM Success AND independent KKT):
//   A1 our wrapper vs raw HPIPM C API on identical data (wrapper overhead);
//   A2 modes/tolerances; A3 masked rows physically removed (cost of fixed dimensions);
//   A4 OCS2-equivalent subproblems: no inequalities (projected: unconstrained LQ) and equality-only;
//   A5 equality elimination by null-space projection (+ projection time, primal agreement);
//   A6 HPIPM partial condensing.
// Part B (SQP on the same data with nonlinear dynamics x+ = Ax + Bu + b + 0.3 tanh(Mx)):
//   B0 solver construction (workspace creation); B1 full convergence from a cold guess;
//   B2 warm-started RTI (1 iteration/tick, shifted guess) with per-component breakdown and heap
//   allocation count.
// Usage: bench_m1_profile [cpu] [samples] [parts: A, B or AB]
#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "support/malloc_counter.hpp"
#include "support/problems/linear_ocp.hpp"
#include "support/qp_transforms.hpp"
#include "support/random_ocp_qp.hpp"
#include "timing.hpp"

#include <blasfeo_target.h>
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>
#include <hpipm_d_part_cond.h>

#include <sched.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace hc;
using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace {

using Clock = std::chrono::steady_clock;
double usSince(Clock::time_point t0) { return std::chrono::duration<double, std::micro>(Clock::now() - t0).count(); }

void pinToCpu(int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (sched_setaffinity(0, sizeof(set), &set) != 0) std::perror("sched_setaffinity");
}

// Median of nanosecond samples, returned in microseconds (summarize() convention).
double median(std::vector<double> v) { return hc::bench::summarize(std::move(v)).median_us; }
// Median of values already in microseconds.
double medianRaw(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  return v.empty() ? 0.0 : v[v.size() / 2];
}

// ------------------------------------------------------------------------------------------------
// Raw HPIPM C API path: the same x0 elimination as the wrapper, but no validation, no copies into our
// containers beyond what HPIPM needs, optional partial condensing (N2 > 0).
struct RawHpipm {
  int N = 0, N2 = 0;
  std::vector<int> nx, nu, nbx, nbu, ng, ns, block;
  std::vector<char> m_dim, m_qp, m_sol, m_arg, m_ws, m_dim2, m_qp2, m_sol2, m_arg2, m_ws2, m_carg, m_cws;
  d_ocp_qp_dim dim{}, dim2{};
  d_ocp_qp qp{}, qp2{};
  d_ocp_qp_sol sol{}, sol2{};
  d_ocp_qp_ipm_arg arg{}, arg2{};
  d_ocp_qp_ipm_ws ws{}, ws2{};
  d_part_cond_qp_arg carg{};
  d_part_cond_qp_ws cws{};
  VectorXd b0, r0, lg0, ug0;
  std::vector<double*> A, B, b, Q, S, R, q, r, lbx, ubx, lbu, ubu, C, D, lg, ug;
  std::vector<int*> idxbx, idxbu;

  int lq_override = -1, itref_override = -1;  // -1: mode default

  void configure(d_ocp_qp_dim* d, hpipm_mode mode, double tol, int iter_max, d_ocp_qp_ipm_arg* a,
                 std::vector<char>& mem) const {
    mem.resize(d_ocp_qp_ipm_arg_memsize(d));
    d_ocp_qp_ipm_arg_create(d, a, mem.data());
    d_ocp_qp_ipm_arg_set_default(mode, a);
    if (lq_override >= 0) a->lq_fact = lq_override;          // before ws creation: workspace layout
    if (itref_override >= 0) a->itref_corr_max = itref_override;
    d_ocp_qp_ipm_arg_set_iter_max(&iter_max, a);
    d_ocp_qp_ipm_arg_set_tol_stat(&tol, a);
    d_ocp_qp_ipm_arg_set_tol_eq(&tol, a);
    d_ocp_qp_ipm_arg_set_tol_ineq(&tol, a);
    d_ocp_qp_ipm_arg_set_tol_comp(&tol, a);
  }

  RawHpipm(const ocp::OcpQp& src, hpipm_mode mode, double tol, int iter_max, int n2 = 0, int lq = -1, int itref = -1)
      : N(src.horizon()), N2(n2), lq_override(lq), itref_override(itref) {
    for (int k = 0; k <= N; ++k) {
      const auto& d = src.dims(k);
      nx.push_back(k == 0 ? 0 : d.nx); nu.push_back(d.nu); nbx.push_back(d.nbx); nbu.push_back(d.nbu);
      ng.push_back(d.ng); ns.push_back(0);
    }
    m_dim.resize(d_ocp_qp_dim_memsize(N));
    d_ocp_qp_dim_create(N, &dim, m_dim.data());
    d_ocp_qp_dim_set_all(nx.data(), nu.data(), nbx.data(), nbu.data(), ng.data(), ns.data(), &dim);
    m_qp.resize(d_ocp_qp_memsize(&dim)); d_ocp_qp_create(&dim, &qp, m_qp.data());
    m_sol.resize(d_ocp_qp_sol_memsize(&dim)); d_ocp_qp_sol_create(&dim, &sol, m_sol.data());
    configure(&dim, mode, tol, iter_max, &arg, m_arg);
    m_ws.resize(d_ocp_qp_ipm_ws_memsize(&dim, &arg)); d_ocp_qp_ipm_ws_create(&dim, &arg, &ws, m_ws.data());
    if (N2 > 0) {
      block.resize(static_cast<std::size_t>(N2 + 1));
      d_part_cond_qp_compute_block_size(N, N2, block.data());
      m_dim2.resize(d_ocp_qp_dim_memsize(N2)); d_ocp_qp_dim_create(N2, &dim2, m_dim2.data());
      d_part_cond_qp_compute_dim(&dim, block.data(), &dim2);
      m_carg.resize(d_part_cond_qp_arg_memsize(N2)); d_part_cond_qp_arg_create(N2, &carg, m_carg.data());
      d_part_cond_qp_arg_set_default(&carg);
      m_cws.resize(d_part_cond_qp_ws_memsize(&dim, block.data(), &dim2, &carg));
      d_part_cond_qp_ws_create(&dim, block.data(), &dim2, &carg, &cws, m_cws.data());
      m_qp2.resize(d_ocp_qp_memsize(&dim2)); d_ocp_qp_create(&dim2, &qp2, m_qp2.data());
      m_sol2.resize(d_ocp_qp_sol_memsize(&dim2)); d_ocp_qp_sol_create(&dim2, &sol2, m_sol2.data());
      configure(&dim2, mode, tol, iter_max, &arg2, m_arg2);
      m_ws2.resize(d_ocp_qp_ipm_ws_memsize(&dim2, &arg2)); d_ocp_qp_ipm_ws_create(&dim2, &arg2, &ws2, m_ws2.data());
    }
    // Pointer arrays into the source problem (data must outlive this object).
    for (int k = 0; k <= N; ++k) {
      const auto& s = src.stage(k);
      auto p = [](const auto& m) { return const_cast<double*>(m.data()); };
      if (k < N) { A.push_back(p(s.A)); B.push_back(p(s.B)); b.push_back(p(s.b)); }
      Q.push_back(p(s.Q)); S.push_back(p(s.S)); R.push_back(p(s.R)); q.push_back(p(s.q)); r.push_back(p(s.r));
      lbx.push_back(p(s.lbx)); ubx.push_back(p(s.ubx)); lbu.push_back(p(s.lbu)); ubu.push_back(p(s.ubu));
      C.push_back(p(s.C)); D.push_back(p(s.D)); lg.push_back(p(s.lg)); ug.push_back(p(s.ug));
      idxbx.push_back(const_cast<int*>(s.idxbx.data())); idxbu.push_back(const_cast<int*>(s.idxbu.data()));
    }
    b0 = VectorXd::Zero(src.dims(1).nx); r0 = VectorXd::Zero(src.dims(0).nu);
    lg0 = VectorXd::Zero(src.dims(0).ng); ug0 = VectorXd::Zero(src.dims(0).ng);
  }

  struct Out { double pack_us, cond_us, solve_us, expand_us; int iters, status, lq_iters, itref_steps; };

  // From HPIPM's per-iteration statistics (x_ocp_qp_ipm.c): column 13 = LQ factorization used,
  // columns 14/15 = predictor/corrector iterative-refinement steps.
  void readStats(d_ocp_qp_ipm_ws* w, Out& o) const {
    double* stat = nullptr;
    int m = 0;
    d_ocp_qp_ipm_get_stat(w, &stat);
    d_ocp_qp_ipm_get_stat_m(w, &m);
    for (int k = 0; k < o.iters; ++k) {
      o.lq_iters += stat[m * (k + 1) + 13] != 0.0 ? 1 : 0;
      o.itref_steps += static_cast<int>(stat[m * (k + 1) + 14] + stat[m * (k + 1) + 15]);
    }
  }

  Out solve(const ocp::OcpQp& src, ocp::OcpQpSolution* out) {
    Out o{};
    auto t = Clock::now();
    const auto& s0 = src.stage(0);
    b0.noalias() = s0.A * src.x0(); b0 += s0.b; b[0] = b0.data();
    r0.noalias() = s0.S * src.x0(); r0 += s0.r; r[0] = r0.data();
    if (ng[0] > 0) { lg0 = s0.lg - s0.C * src.x0(); ug0 = s0.ug - s0.C * src.x0(); lg[0] = lg0.data(); ug[0] = ug0.data(); }
    d_ocp_qp_set_all(A.data(), B.data(), b.data(), Q.data(), S.data(), R.data(), q.data(), r.data(), idxbx.data(), lbx.data(),
                     ubx.data(), idxbu.data(), lbu.data(), ubu.data(), C.data(), D.data(), lg.data(), ug.data(), nullptr,
                     nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, &qp);
    for (int k = 0; k <= N; ++k) {
      const auto& s = src.stage(k);
      auto p = [](const VectorXd& v) { return const_cast<double*>(v.data()); };
      if (nbu[k]) { d_ocp_qp_set_lbu_mask(k, p(s.mask_lbu), &qp); d_ocp_qp_set_ubu_mask(k, p(s.mask_ubu), &qp); }
      if (nbx[k]) { d_ocp_qp_set_lbx_mask(k, p(s.mask_lbx), &qp); d_ocp_qp_set_ubx_mask(k, p(s.mask_ubx), &qp); }
      if (ng[k]) { d_ocp_qp_set_lg_mask(k, p(s.mask_lg), &qp); d_ocp_qp_set_ug_mask(k, p(s.mask_ug), &qp); }
    }
    o.pack_us = usSince(t);
    if (N2 > 0) {
      t = Clock::now();
      d_part_cond_qp_cond(&qp, &qp2, &carg, &cws);
      o.cond_us = usSince(t);
      t = Clock::now();
      d_ocp_qp_ipm_solve(&qp2, &sol2, &arg2, &ws2);
      o.solve_us = usSince(t);
      d_ocp_qp_ipm_get_status(&ws2, &o.status);
      d_ocp_qp_ipm_get_iter(&ws2, &o.iters);
      readStats(&ws2, o);
      t = Clock::now();
      d_part_cond_qp_expand_sol(&qp, &sol2, &sol, &carg, &cws);
      o.expand_us = usSince(t);
    } else {
      t = Clock::now();
      d_ocp_qp_ipm_solve(&qp, &sol, &arg, &ws);
      o.solve_us = usSince(t);
      d_ocp_qp_ipm_get_status(&ws, &o.status);
      d_ocp_qp_ipm_get_iter(&ws, &o.iters);
      readStats(&ws, o);
    }
    if (out != nullptr) {  // unpack for the independent check (not timed)
      for (int k = 0; k <= N; ++k) {
        const auto ks = static_cast<std::size_t>(k);
        if (k == 0) out->x[0] = src.x0(); else d_ocp_qp_sol_get_x(k, &sol, out->x[ks].data());
        if (nu[k]) d_ocp_qp_sol_get_u(k, &sol, out->u[ks].data());
        if (k < N) d_ocp_qp_sol_get_pi(k, &sol, out->pi[ks].data());
        if (nbu[k]) { d_ocp_qp_sol_get_lam_lbu(k, &sol, out->lam_lbu[ks].data()); d_ocp_qp_sol_get_lam_ubu(k, &sol, out->lam_ubu[ks].data()); }
        if (nbx[k]) { d_ocp_qp_sol_get_lam_lbx(k, &sol, out->lam_lbx[ks].data()); d_ocp_qp_sol_get_lam_ubx(k, &sol, out->lam_ubx[ks].data()); }
        if (ng[k]) { d_ocp_qp_sol_get_lam_lg(k, &sol, out->lam_lg[ks].data()); d_ocp_qp_sol_get_lam_ug(k, &sol, out->lam_ug[ks].data()); }
      }
    }
    return o;
  }
};

// ------------------------------------------------------------------------------------------------
struct Sample { double total_us = 0, pack_us = 0, solve_us = 0, extra_us = 0; int iters = 0; bool accepted = false; double err = 0; };

void report(const std::string& name, const std::vector<Sample>& v) {
  std::vector<double> tot, pack, solve, extra, err;
  double it = 0; int itmax = 0, acc = 0;
  for (const auto& s : v) {
    tot.push_back(s.total_us * 1e3); pack.push_back(s.pack_us * 1e3); solve.push_back(s.solve_us * 1e3); extra.push_back(s.extra_us * 1e3);
    it += s.iters; itmax = std::max(itmax, s.iters); acc += s.accepted ? 1 : 0; err.push_back(s.err * 1e3);
  }
  const auto t = hc::bench::summarize(tot);
  std::printf("  %-46s n=%4zu total[med %8.1f p95 %8.1f p99 %8.1f max %8.1f] pack %6.1f solve %8.1f extra %7.1f | ipm it mean %5.1f max %3d | accepted %5.1f%%",
              name.c_str(), v.size(), t.median_us, t.p95_us, t.p99_us, t.max_us, median(pack), median(solve), median(extra),
              it / static_cast<double>(v.size()), itmax, 100.0 * acc / static_cast<double>(v.size()));
  const double maxerr = *std::max_element(err.begin(), err.end()) * 1e-3;
  if (maxerr > 0) std::printf(" | max |u-u_ref| %.1e", maxerr);
  std::printf("\n");
  std::fflush(stdout);
}

ocp::KktTolerances acceptFor(double tol) { return {std::max(1e-6, 10 * tol), std::max(1e-7, 10 * tol), 1e-8, std::max(1e-6, 10 * tol)}; }

// Repeated solves of `qp` with x0 perturbed per sample (same perturbation sequence for every variant).
std::vector<Sample> sweep(ocp::OcpQp& qp, int samples, const std::function<Sample(ocp::OcpQp&, int)>& solve) {
  const VectorXd x0 = qp.x0();
  std::mt19937 rng(77);
  std::normal_distribution<double> nd(0.0, 0.01);
  std::vector<Sample> out;
  solve(qp, -1);  // warm-up
  for (int i = 0; i < samples; ++i) {
    for (Eigen::Index j = 0; j < x0.size(); ++j) qp.x0()(j) = x0(j) + nd(rng) * (1.0 + std::abs(x0(j)));
    out.push_back(solve(qp, i));
  }
  qp.x0() = x0;
  return out;
}

void partA(int n, int N, int samples) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.seed = 11; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  ocp::OcpQpSolution sol(qp.allDims()), ref(qp.allDims());
  ocp::KktChecker checker(qp.allDims());
  std::printf("A  nx=nu=%d N=%d  (rows/stage: %d input boxes, 12 state boxes, 32 cone + 12 equality general rows; 5-stage contact schedule)\n", n, N, n);

  // Reference solutions per sample (wrapper, BALANCE 1e-8), used for primal agreement of transforms.
  std::vector<std::vector<VectorXd>> u_ref(static_cast<std::size_t>(samples));
  {
    qp::HpipmOcpSolver w(qp.allDims(), qp::HpipmMode::Balance, 100);
    qp::HpipmSettings s; s.iter_max = 100;
    report("A1 wrapper BALANCE 1e-8 (reference)", sweep(qp, samples, [&](ocp::OcpQp& q, int i) {
      const auto t = Clock::now();
      const auto info = w.solve(q, sol, s);
      Sample r{usSince(t), info.pack_us, info.solve_us, info.unpack_us, info.iterations, false, 0};
      r.accepted = info.status == qp::QpStatus::Success && ocp::satisfies(checker.compute(q, sol), acceptFor(1e-8));
      if (i >= 0) u_ref[static_cast<std::size_t>(i)] = sol.u;
      return r;
    }));
  }
  auto raw = [&](const std::string& name, ocp::OcpQp& q, hpipm_mode mode, double tol, int n2) {
    RawHpipm h(q, mode, tol, 100, n2);
    ocp::OcpQpSolution s(q.allDims());
    ocp::KktChecker chk(q.allDims());
    report(name, sweep(q, samples, [&](ocp::OcpQp& qq, int) {
      const auto t = Clock::now();
      const auto out = h.solve(qq, nullptr);
      Sample r{usSince(t), out.pack_us, out.solve_us, out.cond_us + out.expand_us, out.iters, false, 0};
      h.solve(qq, &s);  // repeat (untimed) to unpack for the independent check
      r.accepted = out.status == 0 && ocp::satisfies(chk.compute(qq, s), acceptFor(tol));
      return r;
    }));
  };
  raw("A1 raw HPIPM BALANCE 1e-8", qp, BALANCE, 1e-8, 0);
  raw("A2 raw SPEED_ABS 1e-8", qp, SPEED_ABS, 1e-8, 0);
  raw("A2 raw SPEED 1e-8", qp, SPEED, 1e-8, 0);
  raw("A2 raw SPEED 1e-6", qp, SPEED, 1e-6, 0);
  raw("A2 raw BALANCE 1e-6", qp, BALANCE, 1e-6, 0);
  raw("A2 raw ROBUST 1e-8", qp, ROBUST, 1e-8, 0);
  {
    ocp::OcpQp stripped = test::stripRows(qp, {true, true});
    raw("A3 masked rows removed, BALANCE 1e-8", stripped, BALANCE, 1e-8, 0);
  }
  {
    ocp::OcpQp unc = test::stripRows(qp, {false, false});
    raw("A4 no constraints (OCS2 projected), SPEED", unc, SPEED, 1e-8, 0);
    raw("A4 no constraints (OCS2 projected), BALANCE", unc, BALANCE, 1e-8, 0);
    ocp::OcpQp eq = test::stripRows(qp, {false, true});
    raw("A4 equalities only (OCS2 unprojected), SPEED", eq, SPEED, 1e-8, 0);
    raw("A4 equalities only, BALANCE", eq, BALANCE, 1e-8, 0);
  }
  {
    // A5: equality elimination. Projection is recomputed per sample (as an SQP would per iteration).
    for (auto [mode, label] : {std::pair{qp::HpipmMode::Balance, "BALANCE"}, std::pair{qp::HpipmMode::Speed, "SPEED"}}) {
      test::ProjectedQp proj = test::projectEqualities(qp);
      qp::HpipmOcpSolver w(proj.qp.allDims(), mode, 100);
      ocp::OcpQpSolution rs(proj.qp.allDims()), full(qp.allDims());
      ocp::KktChecker chk(proj.qp.allDims());
      qp::HpipmSettings s; s.iter_max = 100;
      report(std::string("A5 equalities projected out, ") + label, sweep(qp, samples, [&](ocp::OcpQp& q, int i) {
        const auto t = Clock::now();
        proj = test::projectEqualities(q);  // includes QR per stage and the substitution
        const double proj_us = usSince(t);
        const auto info = w.solve(proj.qp, rs, s);
        Sample r{usSince(t), info.pack_us, info.solve_us, proj_us, info.iterations, false, 0};
        r.accepted = info.status == qp::QpStatus::Success && ocp::satisfies(chk.compute(proj.qp, rs), acceptFor(1e-8));
        if (i >= 0) {
          test::recoverPrimal(proj, rs, full);
          for (int k = 0; k < q.horizon(); ++k)
            r.err = std::max(r.err, (full.u[static_cast<std::size_t>(k)] - u_ref[static_cast<std::size_t>(i)][static_cast<std::size_t>(k)]).lpNorm<Eigen::Infinity>());
        }
        return r;
      }));
    }
  }
  for (int n2 : {N / 5, N / 2}) raw("A6 partial condensing N2=" + std::to_string(n2) + ", BALANCE 1e-8", qp, BALANCE, 1e-8, n2);
}

void partB(int n, int N, ocp::QpStrategy strategy) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.seed = 11; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5;
  o.gamma = 0.3;  // nominal trajectory simulated with the nonlinear dynamics: feasible by construction
  const test::RandomOcp rnd = test::makeRandomOcp(o);
  const ocp::OcpQp& qp = rnd.qp;
  const test::LinearOcp problem(qp, o.gamma, rnd.M);
  const bool projected = strategy == ocp::QpStrategy::ProjectEqualities;
  std::printf("%s nx=nu=%d N=%d  SQP on the same structure with nonlinear dynamics (gamma = 0.3), QP strategy %s\n",
              projected ? "BP" : "B ", n, N, projected ? "ProjectEqualities (O1)" : "Full");

  std::vector<double> ctor;
  for (int i = 0; i < 5; ++i) {
    const auto t = Clock::now();
    ocp::SqpSolver tmp(problem, qp::HpipmMode::Balance, 200, 100, strategy);
    ctor.push_back(usSince(t) * 1e3);
  }
  std::printf("  B0 SqpSolver construction (all workspaces incl. HPIPM): median %.1f us (once, never in the loop)\n", median(ctor));

  ocp::SqpSolver sqp(problem, qp::HpipmMode::Balance, 200, 100, strategy);
  auto breakdown = [](const char* name, const std::vector<ocp::SqpResult>& rs) {
    std::vector<double> tot, ev, ed, lin, pk, sv, up, chk, ls, res, lg, pj, rc, rv;
    double it = 0, qit = 0, nev = 0;
    int conv = 0;
    std::map<std::string, int> status;
    for (const auto& r : rs) {
      status[ocp::toString(r.status)]++;
      const auto& t = r.timings;
      tot.push_back(r.time_total_us * 1e3); ev.push_back(t.evaluate_values); ed.push_back(t.evaluate_derivatives);
      lin.push_back(t.linearize); pk.push_back(t.qp_pack); sv.push_back(t.qp_solve); up.push_back(t.qp_unpack);
      chk.push_back(t.qp_check); ls.push_back(t.line_search); res.push_back(t.residuals); lg.push_back(t.logging);
      pj.push_back(t.qp_project); rc.push_back(t.qp_recreate); rv.push_back(t.qp_recover);
      it += r.iterations; qit += r.qp_iterations; nev += t.evaluations_values;
      conv += r.status == ocp::SqpStatus::Converged ? 1 : 0;
    }
    const auto T = hc::bench::summarize(tot);
    const double m = static_cast<double>(rs.size());
    std::printf("  %-28s n=%3zu total[med %8.1f p95 %8.1f p99 %8.1f max %8.1f] sqp it %.2f ipm it %.1f ls evals %.2f converged %d/%zu\n",
                name, rs.size(), T.median_us, T.p95_us, T.p99_us, T.max_us, it / m, qit / m, nev / m, conv, rs.size());
    std::printf("    status:");
    for (const auto& [k, v] : status) std::printf(" %s=%d", k.c_str(), v);
    std::printf("\n");
    std::printf("    median us: eval(values) %.1f | eval(values+derivatives) %.1f | linearize %.1f | qp pack %.1f | HPIPM solve %.1f | unpack %.1f | qp KKT check %.1f | line search %.1f | NLP residuals %.1f | logging %.2f\n",
                medianRaw(ev), medianRaw(ed), medianRaw(lin), medianRaw(pk), medianRaw(sv), medianRaw(up), medianRaw(chk), medianRaw(ls),
                medianRaw(res), medianRaw(lg));
    std::printf("    median us (O1 only): projection + warm-start map %.1f | HPIPM re-creation %.1f | recovery %.1f\n",
                medianRaw(pj), medianRaw(rc), medianRaw(rv));
    std::fflush(stdout);
  };

  // B1: full convergence. A constant "cold" guess (x0 repeated, zero inputs) makes the first linearized
  // QP infeasible for this family (equality rows cannot be met within the narrow input boxes), so the
  // guess is the nominal feasible trajectory perturbed by 5 % noise and x_init is perturbed as well.
  std::vector<ocp::SqpResult> full;
  full.reserve(10);
  std::mt19937 rng(3);
  std::normal_distribution<double> nd(0.0, 0.01), pert(0.0, 0.05);
  ocp::SqpSettings s;
  s.max_iterations = 100;
  for (int i = 0; i < 10; ++i) {
    VectorXd x_init = qp.x0();
    for (Eigen::Index j = 0; j < x_init.size(); ++j) x_init(j) += nd(rng);
    std::vector<VectorXd> xs = rnd.x_nominal, us = rnd.u_nominal;
    for (auto& v : xs) for (Eigen::Index j = 0; j < v.size(); ++j) v(j) += pert(rng) * (1.0 + std::abs(v(j)));
    for (auto& v : us) for (Eigen::Index j = 0; j < v.size(); ++j) v(j) += pert(rng) * (1.0 + std::abs(v(j)));
    full.push_back(sqp.solve(x_init, xs, us, s));
  }
  breakdown("B1 full SQP, perturbed guess", full);

  // B2: warm-started RTI. Converge once from the nominal trajectory, then per tick: x_init = predicted
  // next state + noise, shift, one SQP iteration. Allocations are counted only inside solve().
  std::vector<VectorXd> xs = rnd.x_nominal, us = rnd.u_nominal;
  const auto first = sqp.solve(qp.x0(), xs, us, s);
  std::printf("    RTI initialization: %s after %d iterations\n", ocp::toString(first.status), first.iterations);
  ocp::SqpSettings rti = s;
  rti.max_iterations = 1;
  std::vector<ocp::SqpResult> ticks;
  ticks.reserve(200);
  long allocations = 0;
  // The synthetic problem is stage-indexed (bounds and equalities are built around a fixed nominal
  // trajectory), so the receding-horizon shift would misalign the guess; the warm start is the previous
  // solution and x_init is perturbed around the nominal initial state each tick.
  for (int t = 0; t < 200; ++t) {
    VectorXd x_init = qp.x0();
    for (Eigen::Index j = 0; j < x_init.size(); ++j) x_init(j) += nd(rng);
    test::startCountingAllocations();
    const ocp::SqpResult r = sqp.solve(x_init, xs, us, rti);
    const long a = test::stopCountingAllocations();
    ticks.push_back(r);
    if (a > 0) {
      unsigned long sz[16];
      const int m = test::recordedAllocationSizes(sz, 16);
      std::printf("    tick %d: %ld allocation(s), status %s, sizes:", t, a, ocp::toString(ticks.back().status));
      for (int i = 0; i < m; ++i) std::printf(" %lu", sz[i]);
      std::printf("\n");
    }
    allocations += a;
  }
  breakdown("B2 RTI warm (1 it/tick)", ticks);
  std::printf("    heap allocations inside 200 RTI solves: %ld\n", allocations);
}

// Part C: why does one BALANCE IPM iteration cost ~4 unconstrained Riccati solves?
void partC(int n, int N, int samples) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.seed = 11; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  std::printf("C  nx=nu=%d N=%d  per-iteration cost (cost/it in units of one unconstrained Riccati solve)\n", n, N);
  double riccati_us = 0.0;
  auto run = [&](const std::string& name, ocp::OcpQp& q, hpipm_mode mode, double tol, int lq, int itref_max) {
    RawHpipm h(q, mode, tol, 100, 0, lq, itref_max);
    ocp::OcpQpSolution s(q.allDims());
    ocp::KktChecker chk(q.allDims());
    std::vector<double> solve, per_it;
    double lq_it = 0, itref = 0, it = 0;
    int acc = 0;
    const auto v = sweep(q, samples, [&](ocp::OcpQp& qq, int i) {
      const auto out = h.solve(qq, nullptr);
      if (i < 0) return Sample{};  // warm-up: not recorded
      Sample r{out.solve_us + out.pack_us, out.pack_us, out.solve_us, 0, out.iters, false, 0};
      solve.push_back(out.solve_us);
      per_it.push_back(out.iters > 0 ? out.solve_us / out.iters : out.solve_us);
      lq_it += out.lq_iters; itref += out.itref_steps; it += out.iters;
      h.solve(qq, &s);
      r.accepted = out.status == 0 && ocp::satisfies(chk.compute(qq, s), acceptFor(tol));
      acc += r.accepted ? 1 : 0;
      return r;
    });
    const double m = static_cast<double>(v.size());
    const double solve_med = medianRaw(solve), it_med = medianRaw(per_it);
    if (riccati_us == 0.0) riccati_us = solve_med;  // first variant: unconstrained reference
    std::printf("  %-52s solve med %8.1f us | ipm it %5.1f | per it %7.1f us = %5.2f Riccati | LQ-fallback its %5.1f%% | itref steps/it %4.2f | accepted %5.1f%%\n",
                name.c_str(), solve_med, it / m, it_med, it_med / riccati_us, 100.0 * lq_it / std::max(1.0, it), itref / std::max(1.0, it),
                100.0 * acc / m);
    std::fflush(stdout);
  };
  ocp::OcpQp unc = test::stripRows(qp, {false, false});
  run("unconstrained LQ (reference Riccati), BALANCE", unc, BALANCE, 1e-8, -1, -1);
  run("constrained, BALANCE (lq_fact=1, itref_corr=2)", qp, BALANCE, 1e-8, -1, -1);
  run("constrained, BALANCE lq_fact=0", qp, BALANCE, 1e-8, 0, -1);
  run("constrained, BALANCE itref_corr=0", qp, BALANCE, 1e-8, -1, 0);
  run("constrained, BALANCE lq_fact=0 itref_corr=0", qp, BALANCE, 1e-8, 0, 0);
  run("constrained, SPEED", qp, SPEED, 1e-8, -1, -1);
  ocp::OcpQp ineq = test::stripRows(qp, {true, false});
  run("inequalities only (no eq rows), BALANCE", ineq, BALANCE, 1e-8, -1, -1);
  run("inequalities only, BALANCE lq_fact=0 itref_corr=0", ineq, BALANCE, 1e-8, 0, 0);
  run("inequalities only, SPEED", ineq, SPEED, 1e-8, -1, -1);
  {
    test::ProjectedQp proj = test::projectEqualities(qp);
    run("equalities projected, BALANCE 1e-8", proj.qp, BALANCE, 1e-8, -1, -1);
    run("equalities projected, BALANCE 1e-6", proj.qp, BALANCE, 1e-6, -1, -1);
    run("equalities projected, BALANCE lq_fact=0 itref_corr=0", proj.qp, BALANCE, 1e-8, 0, 0);
  }
  // Re-creating all HPIPM structures in place in preallocated (max-size) buffers: the cost of changing
  // dimensions per contact mode without heap allocation.
  {
    RawHpipm h(qp, BALANCE, 1e-8, 100);
    std::vector<double> t_us;
    for (int i = 0; i < 50; ++i) {
      const auto t = Clock::now();
      d_ocp_qp_dim_create(h.N, &h.dim, h.m_dim.data());
      d_ocp_qp_dim_set_all(h.nx.data(), h.nu.data(), h.nbx.data(), h.nbu.data(), h.ng.data(), h.ns.data(), &h.dim);
      d_ocp_qp_create(&h.dim, &h.qp, h.m_qp.data());
      d_ocp_qp_sol_create(&h.dim, &h.sol, h.m_sol.data());
      d_ocp_qp_ipm_arg_create(&h.dim, &h.arg, h.m_arg.data());
      d_ocp_qp_ipm_arg_set_default(BALANCE, &h.arg);
      d_ocp_qp_ipm_ws_create(&h.dim, &h.arg, &h.ws, h.m_ws.data());
      t_us.push_back(usSince(t));
    }
    std::printf("  in-place re-creation of dim/qp/sol/arg/ws (no heap allocation): median %.1f us\n", medianRaw(t_us));
  }
}

}  // namespace

int main(int argc, char** argv) {
  const int cpu = argc > 1 ? std::atoi(argv[1]) : 2;
  const int samples = argc > 2 ? std::atoi(argv[2]) : 200;
  pinToCpu(cpu);
#ifdef NDEBUG
  const char* ndebug = "NDEBUG";
#else
  const char* ndebug = "assertions ON";
#endif
#ifdef __OPTIMIZE__
  const char* opt = "optimized";
#else
  const char* opt = "NOT optimized";
#endif
  std::printf("# bench_m1_profile: CPU %d, %d samples/variant, compiler %s (%s, %s), BLASFEO X64_INTEL_HASWELL=%d, Eigen %d.%d.%d\n",
              cpu, samples, __VERSION__, opt, ndebug,
#ifdef TARGET_X64_INTEL_HASWELL
              1,
#else
              0,
#endif
              EIGEN_WORLD_VERSION, EIGEN_MAJOR_VERSION, EIGEN_MINOR_VERSION);
  std::printf("# times in us; 'extra' = unpack (wrapper) | cond+expand (partial condensing) | projection (A5)\n");
  const std::string parts = argc > 3 ? argv[3] : "AB";
  for (int n : {24, 35})
    for (int N : {25, 50}) {
      if (parts.find('A') != std::string::npos) partA(n, N, samples);
      if (parts.find('B') != std::string::npos) partB(n, N, ocp::QpStrategy::Full);
      if (parts.find('P') != std::string::npos) partB(n, N, ocp::QpStrategy::ProjectEqualities);
      if (parts.find('C') != std::string::npos) partC(n, N, samples);
    }
  return 0;
}
