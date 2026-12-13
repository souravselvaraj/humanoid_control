// M1 numerical investigation: poorly conditioned humanoid-shaped QPs (docs/BENCHMARKS.md, scaling).
// Families (random_ocp_qp generator): cost weights w = 10^U(-e_c, e_c) applied as H = W (M'M + 0.1 I) W
// (so diag(H) spans ~10^(4 e_c)), state scaling T = 10^U(-e_s, e_s). Each sample is a different seed,
// solved cold. Acceptance = HPIPM Success AND the independent KKT check of the ORIGINAL QP in
// original units with the frozen M1 tolerances (stat 1e-6, primal 1e-8, dual 1e-8, comp 1e-6).
// For rejected samples the failing residuals are counted; "floor ratio" = stationarity residual /
// (eps * magnitude of the summed stationarity terms): ~1 means rounding-limited, >> 1 solver-limited.
// Usage: bench_m1_scaling [cpu] [samples_24_10]
#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "humanoid_optimization/qp/projected_hpipm_solver.hpp"
#include "humanoid_optimization/qp/scaled_backend.hpp"
#include "support/dense_qp.hpp"
#include "support/random_ocp_qp.hpp"

#include <proxsuite/proxqp/dense/dense.hpp>
#include <Eigen/Eigenvalues>
#include <sched.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace hc;
using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace {

using Clock = std::chrono::steady_clock;
double usSince(Clock::time_point t) { return std::chrono::duration<double, std::micro>(Clock::now() - t).count(); }

void pinToCpu(int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (sched_setaffinity(0, sizeof(set), &set) != 0) std::perror("sched_setaffinity");
}

const ocp::KktTolerances kTol{1e-6, 1e-8, 1e-8, 1e-6};

// Max over stationarity components of the sum of absolute values of the terms (rounding magnitude).
double stationarityScale(const ocp::OcpQp& qp, const ocp::OcpQpSolution& s) {
  double m = 0.0;
  const int N = qp.horizon();
  for (int k = 0; k <= N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const auto& q = qp.stage(k);
    const auto& d = qp.dims(k);
    VectorXd lg = (q.mask_ug.cwiseProduct(s.lam_ug[ks]) - q.mask_lg.cwiseProduct(s.lam_lg[ks])).cwiseAbs();
    if (d.nu > 0) {
      VectorXd t = q.R.cwiseAbs() * s.u[ks].cwiseAbs() + q.S.cwiseAbs() * s.x[ks].cwiseAbs() + q.r.cwiseAbs();
      if (k < N) t += q.B.cwiseAbs().transpose() * s.pi[ks].cwiseAbs();
      t += q.D.cwiseAbs().transpose() * lg;
      for (int i = 0; i < d.nbu; ++i) t(q.idxbu[static_cast<std::size_t>(i)]) += std::abs(s.lam_ubu[ks](i)) + std::abs(s.lam_lbu[ks](i));
      m = std::max(m, t.maxCoeff());
    }
    if (k > 0) {
      VectorXd t = q.Q.cwiseAbs() * s.x[ks].cwiseAbs() + q.S.cwiseAbs().transpose() * s.u[ks].cwiseAbs() + q.q.cwiseAbs() +
                   s.pi[ks - 1].cwiseAbs();
      if (k < N) t += q.A.cwiseAbs().transpose() * s.pi[ks].cwiseAbs();
      t += q.C.cwiseAbs().transpose() * lg;
      for (int i = 0; i < d.nbx; ++i) t(q.idxbx[static_cast<std::size_t>(i)]) += std::abs(s.lam_ubx[ks](i)) + std::abs(s.lam_lbx[ks](i));
      m = std::max(m, t.maxCoeff());
    }
  }
  return m;
}

struct Variant {
  std::string name;
  std::unique_ptr<qp::OcpQpBackend> backend;
  qp::ScaledBackend* scaled = nullptr;
  // statistics
  std::map<std::string, int> status;
  std::map<std::string, int> failing;
  std::vector<double> time_us, iters, floor_ratio_rejected, floor_ratio_accepted, prox_err;
  int accepted = 0, n = 0;
  double cost_factor_min = 1e300, cost_factor_max = 0, var_min = 1e300, var_max = 0;
};

double median(std::vector<double> v) {
  if (v.empty()) return std::nan("");
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

void runFamily(const char* family, double ec, double es, int n, int N, int samples, bool prox) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5;
  o.cost_condition_exp = ec;
  o.state_scale_exp = es;
  o.seed = 1;
  const auto dims = test::makeRandomOcpQp(o).allDims();
  const int cap = 200;
  auto full = [&](qp::HpipmMode m) { return std::make_unique<qp::HpipmOcpSolver>(dims, m, cap); };
  auto proj = [&](qp::HpipmMode m) { return std::make_unique<qp::ProjectedHpipmSolver>(dims, m, cap); };
  std::vector<Variant> vs;
  auto add = [&](const std::string& name, std::unique_ptr<qp::OcpQpBackend> b, bool scale, int ruiz = 10) {
    Variant v;
    v.name = name;
    if (scale) {
      ocp::ScalingSettings ss;
      ss.iterations = ruiz;
      auto s = std::make_unique<qp::ScaledBackend>(dims, std::move(b), ss);
      v.scaled = s.get();
      v.backend = std::move(s);
    } else {
      v.backend = std::move(b);
    }
    vs.push_back(std::move(v));
  };
  add("unscaled full BALANCE", full(qp::HpipmMode::Balance), false);
  add("unscaled full ROBUST", full(qp::HpipmMode::Robust), false);
  add("unscaled projected BALANCE", proj(qp::HpipmMode::Balance), false);
  add("scaled full BALANCE", full(qp::HpipmMode::Balance), true);
  add("scaled projected BALANCE", proj(qp::HpipmMode::Balance), true);
  add("scaled full SPEED", full(qp::HpipmMode::Speed), true);
  add("scaled projected SPEED", proj(qp::HpipmMode::Speed), true);
  add("scaled projected SPEED_ABS", proj(qp::HpipmMode::SpeedAbs), true);
  add("unscaled projected SPEED", proj(qp::HpipmMode::Speed), false);
  add("cost-factor-only projected BAL", proj(qp::HpipmMode::Balance), true, 0);
  add("1 Ruiz sweep projected BAL", proj(qp::HpipmMode::Balance), true, 1);

  qp::HpipmSettings hs;
  hs.iter_max = cap;
  ocp::KktChecker checker(dims);
  ocp::OcpQpSolution sol(dims);
  for (int i = 0; i < samples; ++i) {
    o.seed = 1000u + static_cast<unsigned>(i);
    const ocp::OcpQp qp = test::makeRandomOcpQp(o);
    ocp::OcpQpSolution ref(dims);
    bool ref_ok = false;
    if (prox) {
      const test::DenseQp d = test::toDense(qp);
      proxsuite::proxqp::dense::QP<double> pq(d.nz, static_cast<int>(d.A.rows()), static_cast<int>(d.C.rows()));
      pq.settings.eps_abs = 1e-9;
      pq.settings.eps_rel = 0.0;
      pq.settings.max_iter = 100000;
      pq.init(d.H, d.g, d.A, d.b, d.C, d.l, d.u);
      pq.solve();
      ref_ok = pq.results.info.status == proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED;
      if (ref_ok) test::fromDense(d, pq.results.x, ref);
    }
    for (Variant& v : vs) {
      sol.setZero();
      const auto t = Clock::now();
      const auto info = v.backend->solve(qp, sol, hs);
      v.time_us.push_back(usSince(t));
      v.iters.push_back(info.iterations);
      ++v.n;
      ++v.status[qp::toString(info.status)];
      if (v.scaled) {
        const auto& si = v.scaled->lastScaling();
        v.cost_factor_min = std::min(v.cost_factor_min, si.cost_factor);
        v.cost_factor_max = std::max(v.cost_factor_max, si.cost_factor);
        v.var_min = std::min(v.var_min, si.min_variable_factor);
        v.var_max = std::max(v.var_max, si.max_variable_factor);
      }
      if (info.status == qp::QpStatus::InvalidInput || info.status == qp::QpStatus::DimensionMismatch ||
          info.status == qp::QpStatus::InconsistentEquality)
        continue;
      const auto r = checker.compute(qp, sol);
      const double floor = std::numeric_limits<double>::epsilon() * stationarityScale(qp, sol);
      const bool ok = info.status == qp::QpStatus::Success && ocp::satisfies(r, kTol);
      if (ok) {
        ++v.accepted;
        v.floor_ratio_accepted.push_back(r.stationarity / floor);
        if (ref_ok) {
          double e = 0.0;
          for (int k = 0; k <= N; ++k) {
            const auto ks = static_cast<std::size_t>(k);
            e = std::max(e, (sol.x[ks] - ref.x[ks]).cwiseAbs().cwiseQuotient((1.0 + ref.x[ks].cwiseAbs().array()).matrix()).maxCoeff());
            if (k < N) e = std::max(e, (sol.u[ks] - ref.u[ks]).cwiseAbs().cwiseQuotient((1.0 + ref.u[ks].cwiseAbs().array()).matrix()).maxCoeff());
          }
          v.prox_err.push_back(e);
        }
      } else {
        v.floor_ratio_rejected.push_back(r.stationarity / floor);
        if (r.stationarity > kTol.stationarity) ++v.failing["stat"];
        if (r.dynamics > kTol.primal) ++v.failing["dyn"];
        if (r.equality > kTol.primal) ++v.failing["eq"];
        if (r.primal > kTol.primal) ++v.failing["ineq"];
        if (r.dual > kTol.dual) ++v.failing["dual"];
        if (r.complementarity > kTol.complementarity) ++v.failing["comp"];
        if (!r.finite) ++v.failing["nonfinite"];
      }
    }
  }
  std::printf("%s  nx=nu=%d N=%d  e_cost=%.1f e_state=%.1f  samples=%d%s\n", family, n, N, ec, es, samples,
              prox ? "  (ProxQP dense reference, eps_abs 1e-9)" : "");
  for (const Variant& v : vs) {
    std::string st, fl;
    for (const auto& [k, c] : v.status) st += k + ":" + std::to_string(c) + " ";
    for (const auto& [k, c] : v.failing) fl += k + ":" + std::to_string(c) + " ";
    std::printf("  %-28s accepted %5.1f%% | med %8.1f us | ipm it med %5.1f | status %s| failing %s| floor ratio med acc %.1e rej %.1e",
                v.name.c_str(), 100.0 * v.accepted / std::max(1, v.n), median(v.time_us), median(v.iters), st.c_str(),
                fl.empty() ? "- " : fl.c_str(), median(v.floor_ratio_accepted), median(v.floor_ratio_rejected));
    if (!v.prox_err.empty()) std::printf(" | vs ProxQP max rel %.1e", *std::max_element(v.prox_err.begin(), v.prox_err.end()));
    if (v.scaled) std::printf(" | c [%.1e, %.1e] d [%.1e, %.1e]", v.cost_factor_min, v.cost_factor_max, v.var_min, v.var_max);
    std::printf("\n");
  }
  std::fflush(stdout);
}

// The configuration that produced the "7.9 % accepted" row in bench_m1_ocp_qp: ONE problem (seed 11),
// x0 perturbed per sample (1 % relative noise), cold solves, iteration cap 100. Also reports the
// spread of the stage Hessian eigenvalues of that problem.
void reproduceOriginal(int n, int N, int samples) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.seed = 11; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5; o.cost_condition_exp = 3.0; o.state_scale_exp = 1.5;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  double cond_max = 0.0, eig_min = 1e300, eig_max = 0.0;
  for (int k = 1; k < N; ++k) {
    const auto& st = qp.stage(k);
    const int nu = qp.dims(k).nu, nx = qp.dims(k).nx;
    MatrixXd H(nu + nx, nu + nx);
    H << st.R, st.S, st.S.transpose(), st.Q;
    Eigen::SelfAdjointEigenSolver<MatrixXd> es(H);
    const double lo = es.eigenvalues().minCoeff(), hi = es.eigenvalues().maxCoeff();
    eig_min = std::min(eig_min, lo); eig_max = std::max(eig_max, hi);
    cond_max = std::max(cond_max, hi / lo);
  }
  std::printf("reproduction of the M1 '7.9 %%' row: nx=nu=%d N=%d seed 11, x0 perturbed, %d samples; stage Hessian eigenvalues in [%.1e, %.1e], max stage condition %.1e\n",
              n, N, samples, eig_min, eig_max, cond_max);
  const auto dims = qp.allDims();
  struct V {
    const char* name;
    std::unique_ptr<qp::OcpQpBackend> b;
    int acc = 0;
    std::map<std::string, int> st{};
    std::vector<double> t{};
  };
  std::vector<V> vs;
  vs.push_back({"unscaled full BALANCE cap 100", std::make_unique<qp::HpipmOcpSolver>(dims, qp::HpipmMode::Balance, 100), 0, {}, {}});
  vs.push_back({"unscaled projected BALANCE cap 100", std::make_unique<qp::ProjectedHpipmSolver>(dims, qp::HpipmMode::Balance, 100), 0, {}, {}});
  vs.push_back({"unscaled projected SPEED cap 100", std::make_unique<qp::ProjectedHpipmSolver>(dims, qp::HpipmMode::Speed, 100), 0, {}, {}});
  vs.push_back({"scaled projected BALANCE cap 100", std::make_unique<qp::ScaledBackend>(dims, std::make_unique<qp::ProjectedHpipmSolver>(dims, qp::HpipmMode::Balance, 100)), 0, {}, {}});
  qp::HpipmSettings hs;
  hs.iter_max = 100;
  ocp::KktChecker checker(dims);
  ocp::OcpQpSolution sol(dims);
  const VectorXd x0n = qp.x0();
  std::mt19937 rng(123);
  std::normal_distribution<double> nd(0.0, 0.01);
  for (int i = 0; i < samples; ++i) {
    for (Eigen::Index j = 0; j < x0n.size(); ++j) qp.x0()(j) = x0n(j) + nd(rng) * (1.0 + std::abs(x0n(j)));
    for (V& v : vs) {
      sol.setZero();
      const auto t = Clock::now();
      const auto info = v.b->solve(qp, sol, hs);
      v.t.push_back(usSince(t));
      ++v.st[qp::toString(info.status)];
      if (info.status == qp::QpStatus::Success && ocp::satisfies(checker.compute(qp, sol), kTol)) ++v.acc;
    }
  }
  for (const V& v : vs) {
    std::string st;
    for (const auto& [k, c] : v.st) st += k + ":" + std::to_string(c) + " ";
    std::printf("  %-36s accepted %5.1f%% | med %8.1f us | status %s\n", v.name, 100.0 * v.acc / samples, median(v.t), st.c_str());
  }
  std::fflush(stdout);
}

// Disentangles the seed-11 reproduction: (a) unperturbed x0, (b) the original absolute-floor
// perturbation, (c) a purely relative perturbation (1 % of |x0_j|); ProxQP status on (b) as an
// independent feasibility verdict.
void diagnoseSeed11(int n, int N, int samples) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.seed = 11; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5; o.cost_condition_exp = 3.0; o.state_scale_exp = 1.5;
  ocp::OcpQp qp = test::makeRandomOcpQp(o);
  const auto dims = qp.allDims();
  qp::HpipmOcpSolver full(dims, qp::HpipmMode::Balance, 200);
  qp::ProjectedHpipmSolver proj(dims, qp::HpipmMode::Balance, 200);
  qp::HpipmSettings hs;
  hs.iter_max = 200;
  ocp::KktChecker checker(dims);
  ocp::OcpQpSolution sol(dims);
  const VectorXd x0n = qp.x0();
  std::printf("seed-11 diagnosis nx=nu=%d N=%d (|x0| entries in [%.1e, %.1e])\n", n, N, x0n.cwiseAbs().minCoeff(), x0n.cwiseAbs().maxCoeff());
  for (int mode = 0; mode < 3; ++mode) {
    std::mt19937 rng(123);
    std::normal_distribution<double> nd(0.0, 0.01);
    int acc_full = 0, acc_proj = 0, prox_infeasible = 0, prox_solved = 0, m = mode == 0 ? 1 : samples;
    std::map<std::string, int> st_full, st_proj;
    for (int i = 0; i < m; ++i) {
      for (Eigen::Index j = 0; j < x0n.size(); ++j) {
        const double z = nd(rng);
        qp.x0()(j) = mode == 0 ? x0n(j) : mode == 1 ? x0n(j) + z * (1.0 + std::abs(x0n(j))) : x0n(j) * (1.0 + z);
      }
      sol.setZero();
      auto inf = full.solve(qp, sol, hs);
      ++st_full[qp::toString(inf.status)];
      if (inf.status == qp::QpStatus::Success && ocp::satisfies(checker.compute(qp, sol), kTol)) ++acc_full;
      sol.setZero();
      auto inp = proj.solve(qp, sol, hs);
      ++st_proj[qp::toString(inp.status)];
      if (inp.status == qp::QpStatus::Success && ocp::satisfies(checker.compute(qp, sol), kTol)) ++acc_proj;
      if (mode == 1 && i < 10) {
        const test::DenseQp d = test::toDense(qp);
        proxsuite::proxqp::dense::QP<double> pq(d.nz, static_cast<int>(d.A.rows()), static_cast<int>(d.C.rows()));
        pq.settings.eps_abs = 1e-9;
        pq.settings.eps_rel = 0.0;
        pq.settings.max_iter = 100000;
        pq.settings.primal_infeasibility_solving = false;
        pq.init(d.H, d.g, d.A, d.b, d.C, d.l, d.u);
        pq.solve();
        if (pq.results.info.status == proxsuite::proxqp::QPSolverOutput::PROXQP_PRIMAL_INFEASIBLE) ++prox_infeasible;
        if (pq.results.info.status == proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED) ++prox_solved;
      }
    }
    std::string a, b;
    for (const auto& [k, c] : st_full) a += k + ":" + std::to_string(c) + " ";
    for (const auto& [k, c] : st_proj) b += k + ":" + std::to_string(c) + " ";
    const char* name = mode == 0 ? "x0 unperturbed" : mode == 1 ? "x0 + 0.01 N(0,1) (1+|x0|) (original)" : "x0 (1 + 0.01 N(0,1)) (relative)";
    std::printf("  %-40s n=%3d | full BALANCE acc %5.1f%% [%s] | projected BALANCE acc %5.1f%% [%s]", name, m,
                100.0 * acc_full / m, a.c_str(), 100.0 * acc_proj / m, b.c_str());
    if (mode == 1) std::printf(" | ProxQP on first 10: primal-infeasible %d, solved %d", prox_infeasible, prox_solved);
    std::printf("\n");
  }
  std::fflush(stdout);
}

// Acceptance of the projected BALANCE solve versus the cost-weight spread e_cost (state scale 1.5),
// HPIPM primal regularization reg_prim, and the stage-Hessian condition number of each seed.
void sweepConditioning(int n, int N, int samples) {
  std::printf("conditioning sweep nx=nu=%d N=%d, %d seeds per cell, projected BALANCE cap 200\n", n, N, samples);
  for (double ec : {1.0, 1.5, 2.0, 2.5, 3.0}) {
    test::RandomQpOptions o;
    o.nx = n; o.nu = n; o.N = N; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
    o.contact_schedule = true; o.segment = 5; o.cost_condition_exp = ec; o.state_scale_exp = 1.5; o.seed = 1;
    const auto dims = test::makeRandomOcpQp(o).allDims();
    qp::ProjectedHpipmSolver proj(dims, qp::HpipmMode::Balance, 200);
    qp::HpipmOcpSolver full(dims, qp::HpipmMode::Balance, 200);
    ocp::KktChecker checker(dims);
    ocp::OcpQpSolution sol(dims);
    std::printf("  e_cost %.1f:", ec);
    std::vector<double> cond_acc, cond_rej;
    for (double reg : {-1.0, 1e-10, 1e-8, 1e-6}) {
      qp::HpipmSettings hs;
      hs.iter_max = 200;
      hs.reg_prim = reg;
      int acc = 0, acc_full = 0;
      for (int i = 0; i < samples; ++i) {
        o.seed = 2000u + static_cast<unsigned>(i);
        const ocp::OcpQp qp = test::makeRandomOcpQp(o);
        sol.setZero();
        const auto info = proj.solve(qp, sol, hs);
        const bool ok = info.status == qp::QpStatus::Success && ocp::satisfies(checker.compute(qp, sol), kTol);
        acc += ok ? 1 : 0;
        if (reg < 0.0) {
          sol.setZero();
          const auto inf = full.solve(qp, sol, hs);
          acc_full += inf.status == qp::QpStatus::Success && ocp::satisfies(checker.compute(qp, sol), kTol) ? 1 : 0;
          double cond = 0.0;
          for (int k = 1; k < N; ++k) {
            const auto& st = qp.stage(k);
            MatrixXd H(2 * n, 2 * n);
            H << st.R, st.S, st.S.transpose(), st.Q;
            const VectorXd ev = Eigen::SelfAdjointEigenSolver<MatrixXd>(H, Eigen::EigenvaluesOnly).eigenvalues();
            cond = std::max(cond, ev.maxCoeff() / ev.minCoeff());
          }
          (ok ? cond_acc : cond_rej).push_back(cond);
        }
      }
      if (reg < 0.0) std::printf(" full(default reg) %5.1f%% |", 100.0 * acc_full / samples);
      std::printf(" reg_prim %s %5.1f%%", reg < 0.0 ? "default" : (reg == 1e-10 ? "1e-10" : reg == 1e-8 ? "1e-8" : "1e-6"),
                  100.0 * acc / samples);
    }
    std::printf(" | stage-H condition median: accepted %.1e, rejected %.1e\n", median(cond_acc), median(cond_rej));
  }
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  const int cpu = argc > 1 ? std::atoi(argv[1]) : 2;
  const int s = argc > 2 ? std::atoi(argv[2]) : 100;
  pinToCpu(cpu);
  std::printf("# bench_m1_scaling: CPU %d, compiler %s, HPIPM cold solves, iter cap 200, tol 1e-8; acceptance in original units\n",
              cpu, __VERSION__);
  const std::string parts = argc > 3 ? argv[3] : "RF";
  if (parts.find('D') != std::string::npos) {
    diagnoseSeed11(24, 10, s);
    sweepConditioning(24, 10, s / 2);
  }
  if (parts.find('R') == std::string::npos) return 0;
  reproduceOriginal(24, 10, 3 * s);
  reproduceOriginal(24, 25, s);
  runFamily("well-conditioned  ", 0.0, 0.0, 24, 10, s, true);
  runFamily("poorly-conditioned", 3.0, 1.5, 24, 10, s, true);
  runFamily("cost weights only ", 3.0, 0.0, 24, 10, s, true);
  runFamily("state scaling only", 0.0, 1.5, 24, 10, s, true);
  runFamily("moderate cost 10^1", 1.0, 0.5, 24, 10, s, true);
  runFamily("poorly-conditioned", 3.0, 1.5, 24, 25, s / 2, false);
  runFamily("poorly-conditioned", 3.0, 1.5, 35, 25, s / 3, false);
  return 0;
}
