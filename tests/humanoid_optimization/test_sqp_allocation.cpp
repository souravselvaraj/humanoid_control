// M1: a warm-started SQP solve (linearization, QP, KKT checks, line search, residuals) performs no
// heap allocation after construction, for Euclidean and manifold (SO(3)) problems.
#include <gtest/gtest.h>

#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "support/malloc_counter.hpp"
#include "support/problems/attitude.hpp"
#include "support/problems/pendulum.hpp"

using namespace hc;
using Eigen::VectorXd;

namespace {

void expectAllocationFreeResolve(const ocp::NonlinearOcp& p, const VectorXd& x_init) {
  ocp::SqpSolver sqp(p);
  std::vector<VectorXd> xs(static_cast<std::size_t>(p.horizon() + 1), x_init), us;
  for (int k = 0; k < p.horizon(); ++k) us.push_back(VectorXd::Zero(p.structure(k).nu));
  ocp::SqpSettings s;
  s.max_iterations = 100;
  ASSERT_EQ(sqp.solve(x_init, xs, us, s).status, ocp::SqpStatus::Converged);  // warm-up (not counted)

  const VectorXd x_next = xs[1];
  ocp::shiftTrajectory(xs, us);
  test::startCountingAllocations();
  const auto r = sqp.solve(x_next, xs, us, s);
  const long allocations = test::stopCountingAllocations();
  EXPECT_EQ(allocations, 0);
  EXPECT_EQ(r.status, ocp::SqpStatus::Converged);
  EXPECT_GE(r.iterations, 1);
}

}  // namespace

TEST(SqpAllocation, PendulumResolveIsAllocationFree) {
  test::PendulumOptions o;
  o.N = 40;
  VectorXd x_init(2);
  x_init << M_PI - 0.1, 0.2;
  expectAllocationFreeResolve(test::Pendulum(o), x_init);
}

TEST(SqpAllocation, AttitudeResolveIsAllocationFree) {
  VectorXd x_init = VectorXd::Zero(7);
  x_init(3) = 1.0;
  expectAllocationFreeResolve(test::Attitude(test::AttitudeOptions{}), x_init);
}
