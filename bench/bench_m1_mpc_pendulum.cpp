// M1 benchmark: is one SQP iteration per tick (RTI) enough? Closed-loop pendulum MPC on a separately
// integrated plant (RK4, 10 substeps per control interval) with an unmodelled constant torque.
// Controllers: converged SQP (<= 50 iterations), RTI-1 with and without line search, RTI-2.
// Scenarios: (A) disturbance rejection from pi - 0.1; (B) as A plus an impulse (+1.5 rad/s) at 1 s;
// (C) start at pi - 0.4 (not holdable: m g l sin 0.4 = 3.8 > u_max) with soft state constraints.
// Publication rule: Converged or IterationLimit with an accepted QP; otherwise the previous input is
// held (stand-in for the fallback logic of M8) and the tick is counted as rejected.
// Usage: bench_m1_mpc_pendulum [cpu]
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "support/problems/pendulum.hpp"
#include "timing.hpp"

#include <sched.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace hc;
using Eigen::VectorXd;

namespace {

void pinToCpu(int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (sched_setaffinity(0, sizeof(set), &set) != 0) std::perror("sched_setaffinity");
}

struct Scenario {
  std::string name;
  Eigen::Vector2d x0;
  double kick = 0.0;  // rad/s added to the plant velocity at t = 1 s
  bool soft = false;
};

struct Controller {
  std::string name;
  int max_iterations;
  bool line_search;
};

void run(const Scenario& sc, const Controller& c) {
  test::PendulumOptions o;
  o.N = 30;
  o.soft_state_constraints = sc.soft;
  const test::Pendulum model(o);
  ocp::SqpSolver sqp(model, qp::HpipmMode::Balance, 200, 200);
  ocp::SqpSettings s;
  s.max_iterations = c.max_iterations;
  s.line_search = c.line_search;
  s.qp.iter_max = 200;

  const int ticks = 200;  // 10 s
  const double disturbance = 0.2;
  Eigen::Vector2d x = sc.x0;
  std::vector<VectorXd> xs(static_cast<std::size_t>(o.N + 1), VectorXd(x)), us(static_cast<std::size_t>(o.N), VectorXd::Zero(1));
  std::vector<double> latency;
  double u_applied = 0.0, cost = 0.0, max_wall_violation = 0.0, max_stat = 0.0, max_primal = 0.0, iters = 0.0;
  int rejected = 0;
  for (int t = 0; t < ticks; ++t) {
    if (t == 20 && sc.kick != 0.0) x(1) += sc.kick;
    const auto r = sqp.solve(VectorXd(x), xs, us, s);
    latency.push_back(r.time_total_us * 1e3);
    iters += r.iterations;
    const bool usable = r.status == ocp::SqpStatus::Converged || r.status == ocp::SqpStatus::IterationLimit;
    if (usable) {
      u_applied = us[0](0);
      max_stat = std::max(max_stat, r.residuals.stationarity);
      max_primal = std::max(max_primal, r.residuals.maxPrimal());
    } else {
      ++rejected;
      // Re-initialize the guess from the measured state after a rejected tick.
      for (auto& xk : xs) xk = x;
      for (auto& uk : us) uk.setZero();
    }
    cost += 0.5 * (std::pow(x(0) - M_PI, 2) + 0.1 * x(1) * x(1) + 0.01 * u_applied * u_applied);
    for (int i = 0; i < 10; ++i) {
      x = model.rk4(x, u_applied + disturbance, o.dt / 10.0);
      max_wall_violation = std::max(max_wall_violation, -o.wall - std::sin(x(0)));
    }
    if (usable) ocp::shiftTrajectory(xs, us);
  }
  const auto st = hc::bench::summarize(latency);
  // Angle error modulo 2 pi (a full revolution reaches the same upright state).
  const double err = std::abs(std::remainder(x(0) - M_PI, 2.0 * M_PI));
  std::printf("%-30s %-16s lat_us[med %7.1f p95 %7.1f p99 %7.1f max %7.1f] iters/tick %5.2f cost %9.3f final_err %.4f "
              "wall_viol %.4f rejected %3d max_stat %.1e max_primal %.1e\n",
              sc.name.c_str(), c.name.c_str(), st.median_us, st.p95_us, st.p99_us, st.max_us, iters / ticks, cost, err,
              std::max(0.0, max_wall_violation), rejected, max_stat, max_primal);
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  pinToCpu(argc > 1 ? std::atoi(argv[1]) : 2);
  std::printf("# bench_m1_mpc_pendulum: N = 30, dt = 0.05 s, 200 ticks, plant RK4 x10 substeps, disturbance 0.2 N m\n");
  const std::vector<Scenario> scenarios = {
      {"A disturbance", Eigen::Vector2d(M_PI - 0.1, 0.0), 0.0, false},
      {"B disturbance+kick", Eigen::Vector2d(M_PI - 0.1, 0.0), 1.5, false},
      {"C unholdable start (soft)", Eigen::Vector2d(M_PI - 0.4, 0.3), 0.0, true},
  };
  const std::vector<Controller> controllers = {
      {"SQP converged", 50, true}, {"RTI-1 LS", 1, true}, {"RTI-1 no-LS", 1, false}, {"RTI-2 LS", 2, true}};
  for (const auto& sc : scenarios)
    for (const auto& c : controllers) run(sc, c);
  return 0;
}
