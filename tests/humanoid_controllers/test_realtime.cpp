// Realtime scheduler (M8): the MPC on a worker thread, triple-buffer handoffs, activation at t0 + delay, the
// control loop paced at 500 Hz of wall time. In the tsan preset the same run checks the handoffs for data
// races (TSan halts on the first report); the functional checks are skipped there (TSan slows the MPC ~10x).
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "humanoid_safety/safety_supervisor.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

using namespace hc;

#if defined(__SANITIZE_THREAD__)
constexpr bool kTsan = true;
#else
constexpr bool kTsan = false;
#endif

TEST(Realtime, MpcWorkerThreadStandsAndWalks) {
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
  bool fell = false;
  const auto start = std::chrono::steady_clock::now();
  const long n = kTsan ? 1000 : 3000;  // 2 s (TSan) or 6 s
  for (long tick = 0; tick < n; ++tick) {
    std::this_thread::sleep_until(start + std::chrono::microseconds(2000 * tick));  // 500 Hz of wall time
    const double t = 0.002 * static_cast<double>(tick);
    // Two corrupted plans on the worker thread (D-041; the fault request crosses threads through atomics, which
    // the tsan preset checks): rejected by the gate, continued from, covered by the active policy.
    if (tick == n / 2) ctl.injectPlanFault(mpc::PlanFault::Defect, 2);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));  // the ground-truth state's own time
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (sim.groundTruth().q(2) < 0.5) {
      fell = true;
      break;
    }
  }
  const auto& s = ctl.status();
  std::printf("  [realtime%s] fell %d, MPC outputs %ld published %ld, deadline misses %ld, inputs dropped %ld, stale %ld, recoveries %ld, steps %d\n",
              kTsan ? ", tsan" : "", fell, s.mpc_ticks, s.mpc_published, s.deadline_misses, s.inputs_dropped, s.stale_ticks, s.recoveries, s.steps);
  EXPECT_GT(s.mpc_published, 0);
  if (kTsan) return;
  EXPECT_GE(s.mpc_ticks - s.mpc_published, 1);  // the injected plans were rejected
  EXPECT_FALSE(fell);
  EXPECT_GE(s.mpc_published, 200);
  // Wall-clock test on a non-real-time laptop kernel with other load: a late worker can leave a few stale ticks
  // (observed: 0-2 of 2000 at load average ~3). The design tolerates them (held references; the supervisor
  // escalates after 50 consecutive), so the outcome bound is well below that, not zero.
  EXPECT_LE(s.stale_ticks, 25);
  EXPECT_EQ(s.recoveries, 0);  // a stale streak past the 40 ms grace would stop the gait (D-041)
  EXPECT_GE(s.steps, 3);
}

// Fault on the realtime path: the MPC worker stalls 0.3 s while standing. The policy expires (validity 0.1 s),
// the controller counts stale ticks and holds positions; the supervisor (stale-policy streak > 100 ms) takes
// over with the joint hold (double support); the robot keeps standing.
TEST(Realtime, WorkerStallGivesStalePolicyAndSupervisorHold) {
  if (kTsan) GTEST_SKIP() << "timing-dependent; the race check is RealtimeMpcWorkerThreadStandsAndWalks";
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
  ctl.own_fallback = false;
  ctl.setScheduler(controllers::MpcScheduler::Realtime);
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max);
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  const auto start = std::chrono::steady_clock::now();
  long stale_prev = 0;
  double t_hold = -1.0;
  for (long tick = 0; tick < 2000; ++tick) {  // 4 s
    std::this_thread::sleep_until(start + std::chrono::microseconds(2000 * tick));
    const double t = 0.002 * static_cast<double>(tick);
    if (tick == 1000) ctl.injectWorkerStall(0.3);  // t = 2 s
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));  // the ground-truth state's own time
    const auto& out = ctl.update(t, st, cmd);
    safety::ControllerHealth h;
    h.ok = out.ok;
    h.policy_stale = ctl.status().stale_ticks > stale_prev;
    h.double_support = ctl.status().contact[0] && ctl.status().contact[1];
    stale_prev = ctl.status().stale_ticks;
    sup.apply(g.t, sim.observe(), st, h, cmd);
    if (t_hold < 0.0 && sup.status().mode == safety::Mode::Fallback) t_hold = t;
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
  g = sim.groundTruth();
  std::printf("  [stall] stale ticks %ld, supervisor %s (hold from %.3f s), base height %.3f m\n", ctl.status().stale_ticks,
              safety::toString(sup.status().mode), t_hold, g.q(2));
  EXPECT_GT(ctl.status().stale_ticks, 50);
  EXPECT_EQ(sup.status().mode, safety::Mode::Fallback);
  EXPECT_TRUE(sup.status().latched & safety::kPolicyStale);
  EXPECT_GT(t_hold, 2.0);
  EXPECT_GT(g.q(2), 0.7);
}

// Review finding 5 (D-041): worker stalls spanning several MPC periods while walking. The inputs issued during the
// stall are dropped (the worker solves the latest), and the next solve shifts its warm start by the elapsed time.
// A 40 ms stall stays within the policy's validity: no recovery, the walk continues. A 150 ms stall makes the policy
// expire: the bounded recovery stops the gait and the robot stands (no fall).
namespace {
struct StallRun {
  bool fell = false;
  long dropped = 0, stale = 0, recoveries = 0, published = 0, lost = 0;
  int max_shift = 0, steps = 0;
};
StallRun walkWithStall(double stall) {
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
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  StallRun r;
  const auto start = std::chrono::steady_clock::now();
  for (long tick = 0; tick < 3000; ++tick) {  // 6 s
    std::this_thread::sleep_until(start + std::chrono::microseconds(2000 * tick));
    const double t = 0.002 * static_cast<double>(tick);
    if (tick == 1750) ctl.injectWorkerStall(stall);  // t = 3.5 s (walking)
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (sim.groundTruth().q(2) < 0.5) {
      r.fell = true;
      break;
    }
  }
  const auto& s = ctl.status();
  r.dropped = s.inputs_dropped;
  r.lost = s.outputs_lost;
  r.stale = s.stale_ticks;
  r.recoveries = s.recoveries;
  r.published = s.mpc_published;
  r.max_shift = s.max_shift;
  r.steps = s.steps;
  std::printf("  [stall %.0f ms] fell %d, inputs dropped %ld, outputs lost %ld, max warm-start shift %d stages, stale %ld, recoveries %ld, "
              "steps %d\n", 1e3 * stall, r.fell, r.dropped, r.lost, r.max_shift, r.stale, r.recoveries, r.steps);
  return r;
}
}  // namespace

TEST(Realtime, WorkerStallsSpanningSeveralPeriodsShiftTheWarmStart) {
  if (kTsan) GTEST_SKIP() << "timing-dependent";
  const StallRun a = walkWithStall(0.04);
  EXPECT_FALSE(a.fell);
  EXPECT_GE(a.dropped, 1);       // requests issued during the stall were never solved
  EXPECT_GE(a.max_shift, 2);     // the solve after the stall shifted its warm start by the elapsed time (> 1 period)
  EXPECT_EQ(a.recoveries, 0);    // within the policy's validity
  EXPECT_GE(a.steps, 3);
  const StallRun b = walkWithStall(0.15);
  EXPECT_FALSE(b.fell);
  EXPECT_GT(b.stale, 0);
  EXPECT_EQ(b.recoveries, 1);    // the policy expired: stop, finish the step, stand
  EXPECT_GE(b.max_shift, 6);     // warm start shifted across the stall (within the horizon: not re-seeded)
}

// D-053: late and expired policies. A worker stall delays the request being solved. A certified output received after
// its due time t0 + policy_delay but within mpc.max_policy_lateness is activated on receipt and counted late; a later one
// is counted expired and never activated (the previous policy, or the recovery, stays in force).
namespace {
struct ArrivalRun {
  long on_time = 0, late = 0, expired = 0, late_activated = 0;
  bool expired_activated = false, fell = false;
};
ArrivalRun standWithStall(double stall, double max_lateness) {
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
  cfg.set("mpc.max_policy_lateness", std::to_string(max_lateness));
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  ctl.setScheduler(controllers::MpcScheduler::Realtime);
  common::RobotState st;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  ArrivalRun r;
  std::vector<std::uint64_t> late_seq, expired_seq;
  late_seq.reserve(64);
  expired_seq.reserve(64);
  const auto start = std::chrono::steady_clock::now();
  for (long tick = 0; tick < 1500; ++tick) {  // 3 s; the MPC starts at 1 s
    std::this_thread::sleep_until(start + std::chrono::microseconds(2000 * tick));
    const double t = 0.002 * static_cast<double>(tick);
    if (tick == 1000) ctl.injectWorkerStall(stall);  // t = 2 s
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));
    ctl.update(t, st, cmd);
    const auto& s = ctl.status();
    if (s.mpc_ticked && s.last_arrival == mpc::PolicyArrival::Late) late_seq.push_back(s.last_request.seq);
    if (s.mpc_ticked && s.last_arrival == mpc::PolicyArrival::Expired) expired_seq.push_back(s.last_request.seq);
    if (s.policy_activated) {
      for (auto q : expired_seq) r.expired_activated = r.expired_activated || q == s.activated_seq;
      for (auto q : late_seq) r.late_activated += q == s.activated_seq;
    }
    sim.setCommand(cmd);
    sim.advance(0.002);
    r.fell = r.fell || sim.groundTruth().q(2) < 0.5;
  }
  const auto& s = ctl.status();
  r.on_time = s.policies_on_time;
  r.late = s.policies_late;
  r.expired = s.policies_expired;
  std::printf("  [stall %.0f ms, max lateness %.0f ms] on time %ld, late %ld (activated %ld), expired %ld (activated %d), fell %d\n",
              1e3 * stall, 1e3 * max_lateness, r.on_time, r.late, r.late_activated, r.expired, r.expired_activated, r.fell);
  return r;
}
}  // namespace

TEST(Realtime, LatePoliciesAreBoundedAndExpiredOnesNeverActivated) {
  if (kTsan) GTEST_SKIP() << "timing-dependent";
  const ArrivalRun late = standWithStall(0.025, 0.05);  // received 25 ms + the solve after the request: late, within 50 ms
  EXPECT_GE(late.late, 1);
  EXPECT_GE(late.late_activated, 1);
  EXPECT_EQ(late.expired, 0);
  EXPECT_FALSE(late.fell);
  const ArrivalRun expired = standWithStall(0.06, 0.01);  // 60 ms + the solve: beyond 20 + 10 ms
  EXPECT_GE(expired.expired, 1);
  EXPECT_FALSE(expired.expired_activated);
  EXPECT_FALSE(expired.fell);
}

// D-053 addendum: in realtime, a pool without helper CPUs is refused (unpinned spinning helpers starved the control thread
// and the worker; measured), unless explicitly allowed for experiments.
TEST(Realtime, PoolWithoutHelperCpusIsRefused) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  const Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                         sim_cfg.getDouble("standing.shoulder_roll"));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  cfg.set("mpc.threads", "2");
  {
    controllers::MpcWbcController ctl(robot, cfg, q0);
    EXPECT_THROW(ctl.setScheduler(controllers::MpcScheduler::Realtime), std::invalid_argument);
    EXPECT_NO_THROW(ctl.setScheduler(controllers::MpcScheduler::Lockstep));  // lockstep: no paced loop to starve
  }
  cfg.set("mpc.allow_unpinned_pool", "true");
  controllers::MpcWbcController ctl(robot, cfg, q0);
  EXPECT_NO_THROW(ctl.setScheduler(controllers::MpcScheduler::Realtime));
}
