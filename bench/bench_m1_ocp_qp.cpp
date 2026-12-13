// M1 benchmark: structured OCP-QPs of humanoid MPC shape solved by HPIPM (BALANCE, tol 1e-8).
// Stage structure (PLAN.md §6, M7 preview): nx = nu in {24, 35}; boxes on all inputs and on 12 states;
// 32 one-sided cone-like rows on 12 "wrench" inputs; 12 stance equality rows; alternating contact
// schedule (5-stage segments: swing stages mask the cones/equalities and fix the wrench inputs to 0).
// Variants: feasible, poorly conditioned (cost weights 10^+-3, state scaling 10^+-1.5), infeasible
// (unreachable terminal box), nearly dependent equalities (with/without compression).
// Each sample: perturb x0, solve (cold / warm primal / warm primal-dual from the previous sample),
// time pack/solve/unpack, then check KKT independently (not timed).
// Usage: bench_m1_ocp_qp [cpu] [budget_seconds_per_config]
#include "humanoid_optimization/ocp/ocp_qp.hpp"
#include "humanoid_optimization/qp/hpipm_ocp_solver.hpp"
#include "support/random_ocp_qp.hpp"
#include "timing.hpp"

#include <sched.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace hc;
using hc::bench::summarize;

namespace {

void pinToCpu(int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (sched_setaffinity(0, sizeof(set), &set) != 0) std::perror("sched_setaffinity");
}

test::RandomQpOptions humanoidShape(int n, int N, unsigned seed) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.seed = seed;
  o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5;
  return o;
}

struct Row {
  std::string name;
  std::vector<double> total, solve, pack;
  std::vector<int> iters;
  std::map<std::string, int> status;
  int accepted = 0;
  double max_stat = 0, max_primal = 0, max_comp = 0;
};

void printRow(const Row& r) {
  const auto t = summarize(r.total), s = summarize(r.solve), p = summarize(r.pack);
  double it_mean = 0; int it_max = 0;
  for (int i : r.iters) { it_mean += i; it_max = std::max(it_max, i); }
  it_mean /= static_cast<double>(std::max<std::size_t>(1, r.iters.size()));
  std::string st;
  for (auto& [k, v] : r.status) st += k + ":" + std::to_string(v) + " ";
  std::printf("%-44s n=%5zu total[med %8.1f p95 %8.1f p99 %8.1f max %8.1f] solve_med %8.1f pack_med %6.1f iters[mean %5.1f max %3d] accepted %5.1f%% | max stat %.1e primal %.1e comp %.1e | %s\n",
              r.name.c_str(), t.samples, t.median_us, t.p95_us, t.p99_us, t.max_us, s.median_us, p.median_us, it_mean, it_max,
              100.0 * r.accepted / static_cast<double>(std::max<std::size_t>(1, r.total.size())), r.max_stat, r.max_primal, r.max_comp, st.c_str());
  std::fflush(stdout);
}

// Runs a receding-horizon-like sequence on one problem: x0 perturbed per sample.
Row runSequence(const std::string& name, ocp::OcpQp qp, qp::WarmStart ws, double budget_s, int max_samples,
                bool compress_equalities = false) {
  Row row;
  row.name = name;
  if (compress_equalities) ocp::maskDependentEqualityRows(qp, 1e-6);
  qp::HpipmOcpSolver solver(qp.allDims(), qp::HpipmMode::Balance, 100);
  ocp::OcpQpSolution sol(qp.allDims());
  ocp::KktChecker checker(qp.allDims());
  qp::HpipmSettings s;
  s.iter_max = 100;
  const Eigen::VectorXd x0_nominal = qp.x0();
  std::mt19937 rng(123);
  std::normal_distribution<double> nd(0.0, 0.01);
  // Warm-up solve (not recorded): first-touch memory and caches.
  solver.solve(qp, sol, s);
  s.warm_start = ws;
  const auto t_budget = std::chrono::steady_clock::now();
  for (int i = 0; i < max_samples; ++i) {
    for (Eigen::Index j = 0; j < qp.x0().size(); ++j) qp.x0()(j) = x0_nominal(j) + nd(rng) * (1.0 + std::abs(x0_nominal(j)));
    const auto t0 = std::chrono::steady_clock::now();
    const auto info = solver.solve(qp, sol, s);
    const auto t1 = std::chrono::steady_clock::now();
    row.total.push_back(std::chrono::duration<double, std::nano>(t1 - t0).count());
    row.solve.push_back(info.solve_us * 1e3);
    row.pack.push_back(info.pack_us * 1e3);
    row.iters.push_back(info.iterations);
    row.status[qp::toString(info.status)]++;
    const auto res = checker.compute(qp, sol);
    const bool ok = info.status == qp::QpStatus::Success && ocp::satisfies(res, {1e-6, 1e-7, 1e-8, 1e-6});
    row.accepted += ok ? 1 : 0;
    if (info.status == qp::QpStatus::Success) {
      row.max_stat = std::max(row.max_stat, res.stationarity);
      row.max_primal = std::max(row.max_primal, res.maxPrimal());
      row.max_comp = std::max(row.max_comp, res.complementarity);
    }
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t_budget).count() > budget_s && i >= 199) break;
  }
  return row;
}

}  // namespace

int main(int argc, char** argv) {
  const int cpu = argc > 1 ? std::atoi(argv[1]) : 2;
  const double budget = argc > 2 ? std::atof(argv[2]) : 20.0;
  pinToCpu(cpu);
  std::printf("# bench_m1_ocp_qp: CPU %d, HPIPM BALANCE tol 1e-8, budget %.0f s/config, latencies in us\n", cpu, budget);
  std::printf("# 'accepted' = HPIPM Success AND independent KKT check (stat 1e-6, primal 1e-7, dual 1e-8, comp 1e-6)\n");

  for (int n : {24, 35}) {
    for (int N : {10, 25, 50, 100}) {
      const std::string tag = "nx=nu=" + std::to_string(n) + " N=" + std::to_string(N);
      const auto o = humanoidShape(n, N, 11);
      printRow(runSequence(tag + " feasible cold", test::makeRandomOcpQp(o), qp::WarmStart::None, budget, 10000));
      printRow(runSequence(tag + " feasible warm-primal", test::makeRandomOcpQp(o), qp::WarmStart::Primal, budget, 10000));
      printRow(runSequence(tag + " feasible warm-primal-dual", test::makeRandomOcpQp(o), qp::WarmStart::PrimalDual, budget, 10000));
      auto oc = o;
      oc.cost_condition_exp = 3.0;
      oc.state_scale_exp = 1.5;
      printRow(runSequence(tag + " poorly-conditioned cold", test::makeRandomOcpQp(oc), qp::WarmStart::None, budget, 10000));
      auto oi = o;
      oi.infeasible = true;
      printRow(runSequence(tag + " infeasible cold", test::makeRandomOcpQp(oi), qp::WarmStart::None, budget / 2, 2000));
      auto od = o;
      od.near_rank_deficient = true;
      printRow(runSequence(tag + " near-dependent eq, raw", test::makeRandomOcpQp(od), qp::WarmStart::None, budget / 4, 500));
      printRow(runSequence(tag + " near-dependent eq, compressed", test::makeRandomOcpQp(od), qp::WarmStart::None, budget / 2, 10000, true));
    }
  }
  return 0;
}
