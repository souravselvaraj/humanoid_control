// M1: warm-started receding-horizon MPC on the pendulum, closing the loop on a separately integrated
// plant (RK4 with 10 substeps per control interval and a constant unmodelled torque disturbance).
// Compares converged SQP per tick with real-time iteration (one SQP iteration per tick). This test
// checks invariants; the measured closed-loop comparison is in bench/bench_m1_mpc_pendulum.
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "support/problems/pendulum.hpp"

#include <cmath>

using namespace hc;
using Eigen::VectorXd;

namespace {

struct ClosedLoop {
  bool all_published_valid = true;
  int rejected_ticks = 0;
  double max_abs_u = 0.0;
  double final_angle_error = 0.0;
  double cost = 0.0;
};

ClosedLoop runClosedLoop(int max_iterations, int ticks) {
  test::PendulumOptions o;
  o.N = 30;
  const test::Pendulum model(o);
  ocp::SqpSolver sqp(model);
  ocp::SqpSettings s;
  s.max_iterations = max_iterations;

  // Start inside the controllable region: holding requires m g l sin(0.1) + disturbance = 1.18 N m
  // < u_max = 2 (from pi - 0.3 it would need 2.9 N m, and every QP is correctly rejected).
  Eigen::Vector2d x(M_PI - 0.1, 0.0);  // plant state
  const double disturbance = 0.2;      // N m, unknown to the controller
  std::vector<VectorXd> xs(static_cast<std::size_t>(o.N + 1), VectorXd(x)), us(static_cast<std::size_t>(o.N), VectorXd::Zero(1));
  ClosedLoop out;
  double u_applied = 0.0;
  for (int t = 0; t < ticks; ++t) {
    const VectorXd x_meas = x;
    const auto r = sqp.solve(x_meas, xs, us, s);
    // Publication rule: converged, or (RTI) an iteration whose QP was accepted. QP failures and line
    // search failures are never applied; the previous input is held instead (a stand-in for the
    // project's fallback logic, which is not part of M1).
    const bool usable = r.status == ocp::SqpStatus::Converged || r.status == ocp::SqpStatus::IterationLimit;
    if (usable) {
      u_applied = us[0](0);
    } else {
      ++out.rejected_ticks;
    }
    out.all_published_valid = out.all_published_valid && std::isfinite(u_applied);
    out.max_abs_u = std::max(out.max_abs_u, std::abs(u_applied));
    out.cost += 0.5 * (std::pow(x(0) - M_PI, 2) + 0.1 * x(1) * x(1) + 0.01 * u_applied * u_applied);
    for (int i = 0; i < 10; ++i) x = model.rk4(x, u_applied + disturbance, o.dt / 10.0);
    ocp::shiftTrajectory(xs, us);
  }
  out.final_angle_error = std::abs(x(0) - M_PI);
  return out;
}

}  // namespace

TEST(RecedingHorizon, ConvergedSqpStabilizesUnderDisturbance) {
  const ClosedLoop c = runClosedLoop(50, 100);
  EXPECT_TRUE(c.all_published_valid);
  EXPECT_EQ(c.rejected_ticks, 0);
  EXPECT_LE(c.max_abs_u, 2.0 + 1e-8);
  RecordProperty("final_angle_error", std::to_string(c.final_angle_error));
  EXPECT_LT(c.final_angle_error, 0.05);  // an offset remains: the disturbance is not modelled
}

TEST(RecedingHorizon, RealTimeIterationRespectsInputLimits) {
  const ClosedLoop c = runClosedLoop(1, 100);
  EXPECT_TRUE(c.all_published_valid);
  EXPECT_LE(c.max_abs_u, 2.0 + 1e-8);
  RecordProperty("final_angle_error", std::to_string(c.final_angle_error));
  RecordProperty("rejected_ticks", c.rejected_ticks);
}
