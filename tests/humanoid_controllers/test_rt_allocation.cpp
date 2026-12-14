// Heap allocations on the real-time path (PLAN §8): after warm-up, one 500 Hz tick of every component the
// RT thread runs - WBC solve, gait planner update and sampling, policy sampling, state estimator, safety
// supervisor - must not allocate. Measured in the MPC walking loop (MuJoCo), on ticks without contact-mode
// changes (a mode change re-sizes the WBC problem once; counted separately).
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/control_loop.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_estimation/error_state_ekf.hpp"
#include "humanoid_estimation/kinematic_kf.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "humanoid_safety/safety_supervisor.hpp"
#include "support/malloc_counter.hpp"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

using namespace hc;

TEST(RealTimePath, NoHeapAllocationPerTickAfterWarmUp) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd q_nominal = q0;
  q0(2) += 0.001;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  ctl.setGait(planning::GaitMode::Walk, 0.1);
  estimation::KinematicKf kf(robot);
  estimation::ErrorStateEkf ekf(robot);  // D-048
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max);
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  kf.reset(g.q.head<3>(), Eigen::Quaterniond(g.q(6), g.q(3), g.q(4), g.q(5)).toRotationMatrix() * g.v.head<3>(), sim.observe());
  ekf.reset(g.q.head<3>(), Eigen::Quaterniond(g.q(6), g.q(3), g.q(4), g.q(5)).toRotationMatrix() * g.v.head<3>(), sim.observe());
  common::MotorCommand cmd;
  cmd.resize(23);
  mpc::PolicySampler sampler(robot);
  mpc::PolicySample sample;
  sampler.allocate(sample);
  long a_ekf = 0, a_wbc = 0, a_plan = 0, a_sample = 0, a_kf = 0, a_sup = 0, measured = 0, a_wbc_mode_change = 0, mode_changes = 0;
  std::array<bool, 2> prev_contact{{true, true}};
  int diag_printed = 0;
  for (long tick = 0; tick < 3500; ++tick) {  // 7 s: settle, MPC start, a few steps
    const double t = 0.002 * static_cast<double>(tick);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));  // the ground-truth state's own time
    const common::RobotObservation obs = sim.observe();
    const auto contact = ctl.status().contact;
    const bool measure = t > 4.0 && !ctl.status().mpc_ticked;  // warm (several steps done); skip lockstep MPC ticks
    if (measure) {
      // Components individually, as the RT thread would run them (copies of the planner keep the controller intact).
      planning::GaitPlanner p = ctl.planner();
      std::array<pinocchio::SE3, 2> soles{{ctl.planner().foothold(0), ctl.planner().foothold(1)}};
      test::startCountingAllocations();
      p.update(t, {false, false}, soles);
      for (int k = 0; k <= 25; ++k) (void)p.sample(t + 0.02 * k);
      a_plan += test::stopCountingAllocations();
      test::startCountingAllocations();
      (void)sampler.sample(ctl.activePolicy(), t, sample);
      a_sample += test::stopCountingAllocations();
      test::startCountingAllocations();
      kf.update(obs, ctl.contactConfidence());
      a_kf += test::stopCountingAllocations();
      test::startCountingAllocations();
      ekf.update(obs, ctl.contactConfidence());
      a_ekf += test::stopCountingAllocations();
      ++measured;
    } else {
      kf.update(obs, ctl.contactConfidence());
      ekf.update(obs, ctl.contactConfidence());
    }
    // The controller tick (lockstep MPC inside on MPC ticks): count only its WBC part on non-MPC ticks.
    const bool mode_change = contact != prev_contact;
    prev_contact = contact;
    if (measure) test::startCountingAllocations();
    const auto& out = ctl.update(t, st, cmd);
    if (measure && !ctl.status().mpc_ticked) {
      const long n = test::stopCountingAllocations();
      if (mode_change || ctl.status().contact != contact) {
        a_wbc_mode_change += n;
        ++mode_changes;
      } else {
        a_wbc += n;
        if (n > 0 && diag_printed < 3) {  // diagnostics: sizes of the first allocations of an offending tick
          unsigned long sz[16];
          const int k = test::recordedAllocationSizes(sz, 16);
          std::printf("  WBC tick t = %.3f: %ld allocations, sizes:", t, n);
          for (int i = 0; i < k; ++i) std::printf(" %lu", sz[i]);
          std::printf("\n");
          ++diag_printed;
        }
      }
    } else if (measure) {
      test::stopCountingAllocations();
    }
    safety::ControllerHealth h;
    h.ok = out.ok;
    h.double_support = ctl.status().contact[0] && ctl.status().contact[1];
    if (measure) test::startCountingAllocations();
    sup.apply(g.t, obs, st, h, cmd);
    if (measure) a_sup += test::stopCountingAllocations();
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
  std::printf("  measured ticks %ld: allocations WBC tick %ld, planner %ld, policy sampling %ld, KF %ld, supervisor %ld | WBC on "
              "contact-mode-change ticks %ld (over %ld ticks)\n",
              measured, a_wbc, a_plan, a_sample, a_kf, a_sup, a_wbc_mode_change, mode_changes);
  ASSERT_GT(measured, 500);
  EXPECT_EQ(a_plan, 0);
  EXPECT_EQ(a_sample, 0);
  EXPECT_EQ(a_kf, 0);
  std::printf("  error-state EKF (D-048): allocations %ld (accepted %ld, valid %d)\n", a_ekf, ekf.status().accepted, ekf.status().valid);
  EXPECT_EQ(a_ekf, 0);
  EXPECT_EQ(a_sup, 0);
  EXPECT_EQ(a_wbc, 0);
  // Contact-mode changes: per-contact-pattern workspaces, pre-warmed (D-045).
  EXPECT_GT(mode_changes, 0);
  EXPECT_EQ(a_wbc_mode_change, 0);
}

// Realtime scheduler: the RT thread's controller tick - including the ticks that hand an input to the MPC
// worker and that take and activate its policies - does not allocate (the worker's own allocations, on its
// thread, are not counted: the counter is per thread). Contact-mode-change ticks are counted separately.
TEST(RealTimePath, RealtimeSchedulerHandoffDoesNotAllocate) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd q_nominal = q0;
  q0(2) += 0.001;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  ctl.setScheduler(controllers::MpcScheduler::Realtime);
  ctl.setGait(planning::GaitMode::Walk, 0.1);
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  long allocs = 0, measured = 0, handoff_ticks = 0, mode_change_allocs = 0;
  const auto start = std::chrono::steady_clock::now();
  for (long tick = 0; tick < 3000; ++tick) {  // 6 s of wall time
    std::this_thread::sleep_until(start + std::chrono::microseconds(2000 * tick));
    const double t = 0.002 * static_cast<double>(tick);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));  // the ground-truth state's own time
    const auto contact = ctl.status().contact;
    const bool measure = t > 3.0;
    if (measure) test::startCountingAllocations();
    ctl.update(t, st, cmd);
    if (measure) {
      const long n = test::stopCountingAllocations();
      if (ctl.status().contact != contact) {
        mode_change_allocs += n;
      } else {
        allocs += n;
        ++measured;
        if (ctl.status().mpc_ticked || std::fmod(t + 1e-9, 0.02) < 0.002) ++handoff_ticks;
      }
    }
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
  std::printf("  realtime: measured ticks %ld (with handoffs %ld): allocations %ld | contact-mode-change ticks: %ld allocations\n",
              measured, handoff_ticks, allocs, mode_change_allocs);
  ASSERT_GT(handoff_ticks, 100);
  EXPECT_EQ(allocs, 0);
  EXPECT_EQ(mode_change_allocs, 0);  // per-contact-pattern workspaces, pre-warmed (D-045)
}

// Review finding 8 (D-045): the COMPLETE operational tick on the real-time thread (controllers::ControlLoop:
// observation check -> KF -> state check -> MPC + WBC (realtime scheduler: the MPC on its worker thread) ->
// safety supervisor) makes no heap allocation on ANY tick after the start, including contact transitions (walking),
// policy handoffs, injected level-QP failures (with their failure classification and torque reuse), a contact
// recovery, and a safety transition (an invalid observation: Damping). The worker's allocations are not counted
// (the counter is per thread).
TEST(RealTimePath, CompleteOperationalTickDoesNotAllocateIncludingTransitionsAndFailures) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd q_nominal = q0;
  q0(2) += 0.001;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  // This test covers allocations on every path; it needs its scripted contact loss under any machine load. A loaded
  // machine delays policies beyond the 10 ms lateness bound, and expired policies (D-053, tested in test_realtime) would
  // stop the walk before the loss. Late activation (also allocation-free) is therefore allowed here.
  cfg.set("mpc.max_policy_lateness", "0.08");
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  ctl.own_fallback = false;
  ctl.setScheduler(controllers::MpcScheduler::Realtime);
  ctl.setGait(planning::GaitMode::Walk, 0.1);
  estimation::ErrorStateEkf kf(robot);  // the bias-aware EKF (D-048) with observation-fault bridging (D-050)
  safety::SafetySettings ss;
  ss.bridge_observation_faults = true;
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max, ss);
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, &kf, &sup, robot.model().nq, robot.model().nv, robot.kNj);
  auto g = sim.groundTruth();
  kf.reset(g.q.head<3>(), Eigen::Quaterniond(g.q(6), g.q(3), g.q(4), g.q(5)).toRotationMatrix() * g.v.head<3>(), sim.observe());
  ctl.initialize(kf.state());
  common::MotorCommand cmd;
  cmd.resize(23);
  common::RobotObservation obs = sim.observe();
  long allocs = 0, measured = 0, transitions = 0, failures = 0, skipped = 0;
  std::array<bool, 2> prev{{true, true}};
  const auto start = std::chrono::steady_clock::now();
  const long n = 3200;  // 6.4 s
  for (long tick = 0; tick < n; ++tick) {
    std::this_thread::sleep_until(start + std::chrono::microseconds(2000 * tick));
    const double t = 0.002 * static_cast<double>(tick);
    if (tick == 2200) ctl.wbc().injectSolverFailures(3);  // numerical failures (classified; torque reused)
    if (tick == 1600) ctl.injectEarlyTouchdown(0);         // a premature touchdown: contact loss and re-contact
    obs = sim.observe();
    if (tick == 1900 || tick == 2500 || (tick >= 2700 && tick < 2703)) obs.joints.dq(3) = std::numeric_limits<double>::quiet_NaN();  // bridged
    if (tick >= n - 40) obs.joints.dq(3) = std::numeric_limits<double>::quiet_NaN();  // link lost: safety transition
    const bool measure = t > 1.2;  // after the MPC start (its cold start runs on the worker)
    const double now = sim.groundTruth().t;  // (the simulator's ground truth allocates: outside the measurement)
    if (measure) test::startCountingAllocations();
    loop.tick(t, now, obs, nullptr, cmd);
    if (measure) {
      const long a = test::stopCountingAllocations();
      allocs += a;
      if (a > 0 && std::getenv("HC_ALLOC_DEBUG")) {
        unsigned long sz[8];
        const int k = test::recordedAllocationSizes(sz, 8);
        std::printf("  tick %ld (t %.3f): %ld allocations, contact %d%d, wbc_ok %d, recovering %d, mpc_ticked %d, sizes:", tick, t, a,
                    ctl.status().contact[0], ctl.status().contact[1], ctl.status().wbc_ok, ctl.status().recovering, ctl.status().mpc_ticked);
        for (int i = 0; i < k; ++i) std::printf(" %lu", sz[i]);
        std::printf("\n");
      }
      ++measured;
      if (ctl.status().contact != prev) ++transitions;
      if (!ctl.status().wbc_ok) ++failures;
      if (!loop.stateOk()) ++skipped;
    }
    prev = ctl.status().contact;
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
  std::printf("  complete tick: measured %ld ticks (contact transitions %ld, contact losses %ld, WBC failures %ld, skipped by the "
              "checkpoints %ld), supervisor %s: allocations %ld\n",
              measured, transitions, ctl.status().contact_losses, failures, skipped, safety::toString(sup.status().mode), allocs);
  ASSERT_GE(transitions, 4);
  ASSERT_GE(failures, 1);
  ASSERT_GE(ctl.status().contact_losses, 1);
  ASSERT_GE(sup.status().bridged_ticks, 5);  // isolated and consecutive invalid packets bridged on the extrapolation
  ASSERT_TRUE(sup.status().mode == safety::Mode::Damping || sup.status().mode == safety::Mode::Fallback);
  ASSERT_TRUE(sup.status().latched & safety::kSensorLost);
  EXPECT_EQ(allocs, 0);
}
