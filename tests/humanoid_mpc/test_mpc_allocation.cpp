// D-053: heap allocations of a warm MPC request (CentroidalMpc::update) in the MPC thread, serial pool, stepping in place
// through a lift-off and an early touchdown (contact-mode changes inside the horizon). The MPC thread is not the real-time
// path (that is the WBC tick, test_rt_allocation), but after warm-up it does not allocate either (was 207 per RTI-1 request:
// Eigen temporaries in the stage derivatives and the gate's sole state).
#include "humanoid_mpc/centroidal_mpc.hpp"
#include "humanoid_mpc/policy.hpp"
#include "humanoid_planning/gait_planner.hpp"
#include "support/malloc_counter.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <string>

using namespace hc;
using Eigen::VectorXd;

TEST(MpcAllocation, WarmRequestsAfterWarmUp) {
  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const auto& m = robot.model();
  const VectorXd q = robot.standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  const Eigen::Vector3d c = pinocchio::centerOfMass(m, d, q);
  planning::GaitSettings gs;
  gs.t_start = 0.9;
  planning::GaitPlanner plan(gs);
  const std::array<pinocchio::SE3, 2> soles{{d.oMf[robot.soleFrame(model::Side::Left)], d.oMf[robot.soleFrame(model::Side::Right)]}};
  plan.reset(0.0, soles[0], soles[1], c);
  plan.setMode(planning::GaitMode::StepInPlace);
  for (int config : {1, 2, 3}) {  // RTI-1, RTI-2, RTI-2 with the QP warm start (D-059)
    const int iterations = std::min(config, 2);
    mpc::MpcSettings s;
    s.iterations = iterations;
    s.qp_warm_start = config == 3;
    mpc::CentroidalMpc mp(robot, q, s);
    mpc::MpcPolicy pol = mp.makePolicy();
    mpc::PolicySampler sampler(robot);
    mpc::PolicySample smp;
    sampler.allocate(smp);
    double t = 0.8;
    planning::GaitPlanner p2 = plan;
    p2.update(t, {false, false}, soles);
    mp.initialize(t, q, VectorXd::Zero(m.nv), p2, pol);
    long total = 0, worst = 0;
    int measured = 0;
    unsigned long sizes[16] = {};
    int nsizes = 0;
    for (int k = 0; k < 55; ++k) {
      t += 0.02;
      const bool touch = t >= 1.76 - 1e-9;
      p2.update(t, {touch, touch}, soles);
      if (!sampler.sample(pol, t, smp)) break;
      const bool measure = k >= 5;
      if (measure) test::startCountingAllocations();
      mp.update(t, smp.q, smp.v, p2, pol);
      if (measure) {
        const long n = test::stopCountingAllocations();
        if (n > worst) {
          worst = n;
          nsizes = test::recordedAllocationSizes(sizes, 16);
        }
        total += n;
        ++measured;
      }
    }
    std::printf("  [MPC thread, RTI-%d%s, serial] %d warm requests: %ld allocations in total, at most %ld in one request", iterations,
                config == 3 ? " QP warm start" : "", measured, total, worst);
    if (nsizes > 0) {
      std::printf(" (sizes:");
      for (int i = 0; i < nsizes; ++i) std::printf(" %lu", sizes[i]);
      std::printf(")");
    }
    std::printf("\n");
    EXPECT_GT(measured, 40);
    EXPECT_EQ(total, 0);
  }
}

// One stage evaluation of the OCP (values only, and with derivatives), stance and swing stages, after warm-up.
TEST(MpcAllocation, StageEvaluation) {
  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const VectorXd q = robot.standingConfiguration(-0.25, 0.5, 0.2);
  mpc::CentroidalOcp ocp(robot, mpc::CentroidalSettings{});
  const VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(q);
  ocp.setStateReference(x);
  ocp.setStance(3, true, false);
  ocp.setSwingReference(3, model::Side::Right, 0.03, 0.0);
  const VectorXd u = ocp.gravityCompensation(x);
  for (int k : {2, 3, ocp.horizon()}) {
    ocp::StageEvaluation e;
    e.allocate(ocp.structure(k), k < ocp.horizon() ? mpc::CentroidalOcp::kNxq : 0, k < ocp.horizon() ? mpc::CentroidalOcp::kNx : 0);
    const VectorXd uk = k < ocp.horizon() ? u : VectorXd::Zero(0);
    for (bool der : {false, true}) {
      ocp.evaluate(k, x, uk, der, e);  // warm-up
      test::startCountingAllocations();
      ocp.evaluate(k, x, uk, der, e);
      const long n = test::stopCountingAllocations();
      unsigned long sizes[16] = {};
      const int ns = test::recordedAllocationSizes(sizes, 16);
      std::printf("  [stage %d, %s] allocations %ld", k, der ? "derivatives" : "values", n);
      for (int i = 0; i < ns; ++i) std::printf(" %lu", sizes[i]);
      std::printf("\n");
      EXPECT_EQ(n, 0) << "stage " << k << (der ? " derivatives" : " values");
    }
  }
}
