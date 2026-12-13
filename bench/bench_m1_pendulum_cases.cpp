// M1 review question: what does a pendulum solve cost? Times the five cases separately (Release):
// (1) cold full nonlinear convergence, (2) one SQP iteration, (3) one HPIPM QP solve, (4) a warm-started
// RTI update, (5) an entire closed-loop simulation (200 ticks of RTI). Problem: pendulum swing-up /
// stabilization, nx = 2, nu = 1, RK4 (dt = 0.05 s), boxes on u and omega, nonlinear wall row.
// Usage: bench_m1_pendulum_cases [cpu]
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "support/problems/pendulum.hpp"
#include "timing.hpp"

#include <sched.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace hc;
using Eigen::VectorXd;

int main(int argc, char** argv) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(argc > 1 ? std::atoi(argv[1]) : 2, &set);
  sched_setaffinity(0, sizeof(set), &set);
  for (int N : {30, 60}) {
    test::PendulumOptions o;
    o.N = N;
    const test::Pendulum p(o);
    ocp::SqpSolver sqp(p);
    ocp::SqpSettings full;
    full.max_iterations = 100;
    std::vector<double> t_full, t_iter, t_qp, t_rti, t_loop;
    int sqp_it = 0, ipm_it = 0, ipm_it_rti = 0, n_rti = 0;
    for (int rep = 0; rep < 200; ++rep) {
      // (1) cold full convergence: swing-up from rest, constant guess
      const VectorXd x0 = VectorXd::Zero(2);
      std::vector<VectorXd> xs(static_cast<std::size_t>(N + 1), x0), us(static_cast<std::size_t>(N), VectorXd::Zero(1));
      const auto r = sqp.solve(x0, xs, us, full);
      t_full.push_back(r.time_total_us * 1e3);
      sqp_it = r.iterations; ipm_it = r.qp_iterations;
      // (2) one SQP iteration and (3) one HPIPM solve, taken from that solve's log
      t_iter.push_back(r.time_total_us / std::max(1, r.iterations) * 1e3);
      t_qp.push_back(sqp.iterationLog().front().qp.solve_us * 1e3);
    }
    // (4) warm RTI updates and (5) the closed loop (plant RK4 x10, 0.2 N m disturbance), from pi - 0.1.
    for (int rep = 0; rep < 20; ++rep) {
      ocp::SqpSettings rti = full;
      rti.max_iterations = 1;
      Eigen::Vector2d x(M_PI - 0.1, 0.0);
      std::vector<VectorXd> xs(static_cast<std::size_t>(N + 1), VectorXd(x)), us(static_cast<std::size_t>(N), VectorXd::Zero(1));
      const auto t0 = std::chrono::steady_clock::now();
      for (int t = 0; t < 200; ++t) {
        const auto r = sqp.solve(VectorXd(x), xs, us, rti);
        t_rti.push_back(r.time_total_us * 1e3);
        ipm_it_rti += r.qp_iterations; ++n_rti;
        const double u = us[0](0);
        for (int i = 0; i < 10; ++i) x = p.rk4(x, u + 0.2, o.dt / 10.0);
        ocp::shiftTrajectory(xs, us);
      }
      t_loop.push_back(std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count());
    }
    auto line = [](const char* name, std::vector<double> v) {
      const auto s = hc::bench::summarize(std::move(v));
      std::printf("  %-44s median %9.1f us  p95 %9.1f  p99 %9.1f  max %9.1f  (n=%zu)\n", name, s.median_us, s.p95_us, s.p99_us, s.max_us, s.samples);
    };
    std::printf("pendulum N=%d (horizon %.1f s), nx=2, nu=1; full SQP: %d SQP its, %d IPM its total; HPIPM BALANCE tol 1e-8\n", N, N * o.dt, sqp_it, ipm_it);
    line("(1) cold full nonlinear convergence", t_full);
    line("(2) one SQP iteration (average within (1))", t_iter);
    line("(3) one HPIPM QP solve (first QP of (1))", t_qp);
    line("(4) warm-started RTI update (1 SQP it)", t_rti);
    std::printf("      RTI: mean IPM iterations per tick %.1f\n", static_cast<double>(ipm_it_rti) / n_rti);
    line("(5) entire closed loop, 200 ticks (incl. plant)", t_loop);
  }
  return 0;
}
