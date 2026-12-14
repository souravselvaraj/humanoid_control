// Closed-loop regression on the MuJoCo plant (ground-truth state): the WBC demos must keep working while
// the MPC integration changes the controller code. Weighted stand and one step; hierarchical stand.
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/control_loop.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_controllers/wbc_demo_controller.hpp"
#include "humanoid_estimation/error_state_ekf.hpp"
#include "humanoid_estimation/kinematic_kf.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/observation_channel.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "humanoid_safety/safety_supervisor.hpp"

#include <Eigen/Geometry>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

using namespace hc;

namespace {

struct LoopResult {
  bool fell = false;
  long failures = 0, fallback = 0;
  int steps = 0, non_foot_contact_ticks = 0;
  double max_com_error = 0.0, max_orientation_error = 0.0;
};

LoopResult runLoop(const std::string& wbc_config, controllers::Demo demo, double duration) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  q0(2) += 0.001;
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  const common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/" + wbc_config);
  controllers::WbcDemoController ctl(robot, cfg, demo);
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  LoopResult r;
  for (double t = 0.0; t < duration; t += 0.002) {
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));  // the ground-truth state's own time
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    const auto& ds = ctl.status();
    if (t > 0.5) r.max_com_error = std::max(r.max_com_error, (ds.com - ds.com_ref).norm());
    r.max_orientation_error = std::max(r.max_orientation_error, ds.orientation_error);
    if (sim.groundTruth().other_contacts > 0) ++r.non_foot_contact_ticks;
    if (sim.groundTruth().q(2) < 0.5) {
      r.fell = true;
      break;
    }
  }
  r.failures = ctl.status().wbc_failures;
  r.fallback = ctl.status().fallback_ticks;
  r.steps = ctl.status().step_count;
  std::printf("  [%s %s] fell %d, failures %ld, fallback %ld, steps %d, max CoM error %.4f m, max pelvis error %.4f rad, non-foot contact ticks %d\n",
              wbc_config.c_str(), controllers::toString(demo), r.fell, r.failures, r.fallback, r.steps, r.max_com_error, r.max_orientation_error,
              r.non_foot_contact_ticks);
  return r;
}

}  // namespace

TEST(WbcClosedLoop, WeightedStandsAndStepsOnceInMujoco) {
  const LoopResult s = runLoop("wbc_weighted.conf", controllers::Demo::Stand, 2.0);
  EXPECT_FALSE(s.fell);
  EXPECT_EQ(s.failures, 0);
  EXPECT_LE(s.max_com_error, 0.002);
  EXPECT_EQ(s.non_foot_contact_ticks, 0);
  const LoopResult p = runLoop("wbc_weighted.conf", controllers::Demo::StepInPlace, 4.5);  // first touchdown near 3.9 s
  EXPECT_FALSE(p.fell);
  EXPECT_EQ(p.failures, 0);
  EXPECT_GE(p.steps, 1);
  EXPECT_LE(p.max_com_error, 0.01);
  EXPECT_LE(p.max_orientation_error, 0.05);
  EXPECT_EQ(p.non_foot_contact_ticks, 0);
}

TEST(WbcClosedLoop, HierarchicalStandsInMujoco) {
  const LoopResult s = runLoop("wbc.conf", controllers::Demo::Stand, 2.0);
  EXPECT_FALSE(s.fell);
  EXPECT_EQ(s.failures, 0);
  EXPECT_LE(s.max_com_error, 0.002);
  EXPECT_EQ(s.non_foot_contact_ticks, 0);
}

namespace {
struct MpcRun {
  bool fell = false;
  long mpc_ticks = 0, mpc_published = 0, stale = 0, wbc_failures = 0;
  int steps = 0, non_foot = 0;
  double max_com_err = 0.0, base_x = 0.0;
};
MpcRun runMpc(planning::GaitMode mode, double vx, double duration) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd q_nominal = q0;
  q0(2) += 0.001;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  cfg.set("mpc.policy_delay", "0.02");
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  ctl.setGait(mode, vx);
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  MpcRun r;
  const long n = std::lround(duration / 0.002);
  for (long tick = 0; tick < n; ++tick) {
    const double t = 0.002 * static_cast<double>(tick);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));  // the ground-truth state's own time
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (t > 1.1) r.max_com_err = std::max(r.max_com_err, (ctl.status().com - ctl.status().com_ref).norm());
    if (sim.groundTruth().other_contacts > 0) ++r.non_foot;
    if (sim.groundTruth().q(2) < 0.5) {
      r.fell = true;
      break;
    }
  }
  const auto& s = ctl.status();
  r.mpc_ticks = s.mpc_ticks;
  r.mpc_published = s.mpc_published;
  r.stale = s.stale_ticks;
  r.wbc_failures = s.wbc_failures;
  r.steps = s.steps;
  r.base_x = sim.groundTruth().q(0);
  std::printf("  [mpc %s] fell %d, MPC ticks %ld published %ld, stale %ld, WBC failures %ld, steps %d, non-foot %d, max CoM error %.4f m, "
              "base x %.3f m\n",
              mode == planning::GaitMode::Stand ? "stand" : "walk", r.fell, r.mpc_ticks, r.mpc_published, r.stale, r.wbc_failures, r.steps,
              r.non_foot, r.max_com_err, r.base_x);
  return r;
}
}  // namespace

// Centroidal MPC + weighted WBC, lockstep, policy delay one MPC period (D-032/D-033): forward walking at
// 0.1 m/s with the LIP reference (about 4 steps after the 1 s MPC start and the 1 s initial double support).
TEST(MpcWbcClosedLoop, WalksForwardOnMpcPlans) {
  const MpcRun r = runMpc(planning::GaitMode::Walk, 0.1, 7.0);
  EXPECT_FALSE(r.fell);
  EXPECT_EQ(r.wbc_failures, 0);
  EXPECT_EQ(r.stale, 0);
  EXPECT_GE(r.mpc_published, r.mpc_ticks - 2);
  EXPECT_GE(r.steps, 4);
  EXPECT_EQ(r.non_foot, 0);
  EXPECT_GT(r.base_x, 0.25);
  EXPECT_LE(r.max_com_err, 0.005);
}

// Centroidal MPC + weighted WBC, lockstep, policy delay one MPC period (the operating condition; D-032):
// standing on the MPC's plans after the settle phase.
TEST(MpcWbcClosedLoop, StandsOnMpcPlansWithOnePeriodPolicyDelay) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd q_nominal = q0;
  q0(2) += 0.001;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  cfg.set("mpc.policy_delay", "0.02");
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  double max_com_err = 0.0;
  bool fell = false;
  for (double t = 0.0; t < 3.0; t += 0.002) {
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));  // the ground-truth state's own time
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (t > 1.1) max_com_err = std::max(max_com_err, (ctl.status().com - ctl.status().com_ref).norm());
    if (sim.groundTruth().q(2) < 0.5) {
      fell = true;
      break;
    }
  }
  const auto& s = ctl.status();
  std::printf("  [mpc stand] fell %d, MPC ticks %ld published %ld, stale %ld, WBC failures %ld, max CoM error %.4f m\n", fell, s.mpc_ticks,
              s.mpc_published, s.stale_ticks, s.wbc_failures, max_com_err);
  EXPECT_FALSE(fell);
  EXPECT_EQ(s.mpc_published, s.mpc_ticks);
  EXPECT_GE(s.mpc_ticks, 100);
  EXPECT_EQ(s.stale_ticks, 0);
  EXPECT_EQ(s.wbc_failures, 0);
  EXPECT_LE(max_com_err, 0.002);
}

// The supervisor's joint-hold fallback, closed loop (D-035): the WBC stands, the controller then reports
// failure from t = 1.5 s; the supervisor must hold within its threshold (double support) and the robot must
// still stand 2.5 s later.
TEST(SafetyClosedLoop, JointHoldFallbackKeepsAStandingRobotUp) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  q0(2) += 0.001;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  controllers::WbcDemoController ctl(robot, common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf"),
                                     controllers::Demo::Stand);
  ctl.own_fallback = false;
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
  double t_fallback = -1.0;
  for (long tick = 0; tick < 2000; ++tick) {
    const double t = 0.002 * static_cast<double>(tick);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));  // the ground-truth state's own time
    const auto& out = ctl.update(t, st, cmd);
    safety::ControllerHealth h;
    h.ok = out.ok && t < 1.5;
    h.double_support = true;
    sup.apply(g.t, sim.observe(), st, h, cmd);
    if (t_fallback < 0.0 && sup.status().mode == safety::Mode::Fallback) t_fallback = t;
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
  g = sim.groundTruth();
  const Eigen::Quaterniond qb(g.q(6), g.q(3), g.q(4), g.q(5));
  const double tilt = std::acos(std::min(1.0, (qb.toRotationMatrix() * Eigen::Vector3d::UnitZ()).z()));
  std::printf("  [fallback] entered at %.3f s, final base height %.3f m, tilt %.4f rad, mode %s\n", t_fallback, g.q(2), tilt,
              safety::toString(sup.status().mode));
  EXPECT_NEAR(t_fallback, 1.5 + 0.002 * sup.settings().max_controller_failures, 0.0021);
  EXPECT_EQ(sup.status().mode, safety::Mode::Fallback);
  EXPECT_GT(g.q(2), 0.7);
  EXPECT_LT(tilt, 0.05);
}

// ---- Validation order of the operational tick (review findings 3 and 6, D-040) ---------------------------------
namespace {
struct KfRig {
  model::RobotModel robot{std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature};
  sim::Simulator sim{std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort,
                     sim::SimulatorOptions{}};
  controllers::WbcDemoController ctl{robot, common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf"),
                                     controllers::Demo::Stand};
  estimation::KinematicKf kf{robot};
  safety::SafetySupervisor sup{robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max};
  controllers::ControlLoop<controllers::WbcDemoController> loop{ctl, &kf, &sup, robot.model().nq, robot.model().nv, robot.kNj};
  common::MotorCommand cmd;
  KfRig() {
    const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
    Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                     sim_cfg.getDouble("standing.shoulder_roll"));
    q0(2) += 0.001;
    sim.reset(q0, Eigen::VectorXd::Zero(29));
    const auto g = sim.groundTruth();
    kf.reset(g.q.head<3>(), Eigen::Quaterniond(g.q(6), g.q(3), g.q(4), g.q(5)).toRotationMatrix() * g.v.head<3>(), sim.observe());
    ctl.initialize(kf.state());
    ctl.own_fallback = false;
    cmd.resize(robot.kNj);
  }
  void step(double t, const common::RobotObservation& obs) {
    loop.tick(t, sim.groundTruth().t, obs, nullptr, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
};
}  // namespace

TEST(SafetyClosedLoop, AnInvalidObservationReachesNeitherTheEstimatorNorTheController) {
  KfRig r;
  for (int k = 0; k < 250; ++k) r.step(0.002 * k, r.sim.observe());
  ASSERT_EQ(r.sup.status().mode, safety::Mode::Nominal);
  // (rejected_count is 1 here: the first tick repeats the observation the filter was initialized with.)
  const long accepted = r.kf.status().accepted, rejected = r.kf.status().rejected_count, failures = r.ctl.status().wbc_failures;
  common::RobotObservation bad = r.sim.observe();
  bad.joints.dq(3) = std::numeric_limits<double>::quiet_NaN();
  r.step(0.5, bad);
  EXPECT_FALSE(r.loop.observationOk());
  EXPECT_EQ(r.loop.skippedTicks(), 1);
  EXPECT_EQ(r.kf.status().accepted, accepted);       // the estimator never saw it ...
  EXPECT_EQ(r.kf.status().rejected_count, rejected);  // ... not even to reject it
  EXPECT_EQ(r.ctl.status().wbc_failures, failures);  // the controller did not run on it
  EXPECT_TRUE(r.kf.state().q.allFinite() && r.kf.state().valid);
  EXPECT_EQ(r.sup.status().mode, safety::Mode::Damping);  // D-035: invalid sensors are an emergency
  EXPECT_TRUE(r.sup.status().latched & safety::kSensorInvalid);
  EXPECT_EQ(r.cmd.tau_ff.norm(), 0.0);
}

TEST(SafetyClosedLoop, AnEstimateInvalidatedByAnObservationGapNeverReachesTheController) {
  KfRig r;
  for (int k = 0; k < 250; ++k) r.step(0.002 * k, r.sim.observe());
  // 30 ms without observations (the plant keeps running on the last command): the next observation is fresh
  // (checkpoint 1 passes) but the estimator refuses to predict across the gap and invalidates its state.
  for (int k = 0; k < 15; ++k) {
    r.sim.setCommand(r.cmd);
    r.sim.advance(0.002);
  }
  const long failures = r.ctl.status().wbc_failures;
  r.step(0.53, r.sim.observe());
  EXPECT_TRUE(r.loop.observationOk());
  EXPECT_STREQ(r.kf.status().rejected, "observation gap");
  EXPECT_FALSE(r.loop.stateOk());
  EXPECT_EQ(r.ctl.status().wbc_failures, failures);
  EXPECT_EQ(r.sup.status().mode, safety::Mode::Damping);
  EXPECT_TRUE(r.sup.status().latched & safety::kStateInvalid);
}

TEST(MpcWbcClosedLoop, TheControllerRefusesAnInvalidStateWithoutEvaluatingIt) {
  // Defense in depth: called directly with an invalid state (no supervisor), the MPC + WBC controller refuses the
  // tick (bounded torque reuse) and recovers on the next valid state.
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd qn = q0;
  q0(2) += 0.001;
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  controllers::MpcWbcController ctl(robot, cfg, qn);
  common::RobotState st;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  for (long tick = 0; tick < 750; ++tick) {
    const double t = 0.002 * static_cast<double>(tick);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    common::RobotState in = st;
    if (tick == 700) in.v(10) = std::numeric_limits<double>::quiet_NaN();
    const long fails = ctl.status().wbc_failures;
    const auto& out = ctl.update(t, in, cmd);
    if (tick == 700) {
      EXPECT_FALSE(out.ok);
      EXPECT_STREQ(out.reason, "invalid state");
      EXPECT_EQ(ctl.status().wbc_failures, fails + 1);
      EXPECT_TRUE(cmd.tau_ff.allFinite());  // the last valid torque, reused
    } else if (tick > 700) {
      EXPECT_TRUE(out.ok) << out.reason;
    }
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
}

// Review finding 2 (D-041): plans rejected persistently while walking (an injected solver failure on every MPC
// tick from t = 5 s) lead to a bounded, safe recovery: no new step, the step in progress is finished on the
// planner's references (supervisor: Degraded, bounded by max_recovery), the robot comes to rest, and the still
// missing policy then gives the supervisor's joint hold. It does not fall and never runs indefinitely on stale
// references. Also from a yawed start (the recovery's heading reference is the planner's absolute yaw), and with a
// deliberately too short bound (the supervisor's kRecoveryTimeout path).
namespace {
struct RecoveryRun {
  bool fell = false;
  long recoveries = 0;
  int steps_at_fault = -1, steps = 0;
  double max_recovery_time = 0.0, t_stand = -1.0, max_ori_error = 0.0;
  safety::Mode mode = safety::Mode::Nominal;
  std::uint32_t latched = 0;
  double transition = -1.0;
  planning::GaitMode planner_mode = planning::GaitMode::Walk;
};
RecoveryRun recoveryRun(double yaw0, double max_recovery) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd qn = q0;
  q0(2) += 0.001;
  const Eigen::Quaterniond qy(Eigen::AngleAxisd(yaw0, Eigen::Vector3d::UnitZ()));
  q0.segment<4>(3) << qy.x(), qy.y(), qy.z(), qy.w();  // Pinocchio (x, y, z, w)
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  controllers::MpcWbcController ctl(robot, cfg, qn);
  ctl.own_fallback = false;
  ctl.setGait(planning::GaitMode::Walk, 0.1, 0.0, 0.0);
  safety::SafetySettings ss;
  ss.max_recovery = max_recovery;
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max, ss);
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, nullptr, &sup, robot.model().nq, robot.model().nv, robot.kNj);
  common::RobotState st;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  RecoveryRun r;
  for (long tick = 0; tick < 4500; ++tick) {  // 9 s
    const double t = 0.002 * static_cast<double>(tick);
    if (tick == 2500) {
      ctl.injectPlanFault(mpc::PlanFault::SolverFailure, 1000000);
      r.steps_at_fault = ctl.status().steps;
    }
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));
    loop.tick(t, g.t, sim.observe(), &st, cmd);
    r.max_recovery_time = std::max(r.max_recovery_time, ctl.status().recovery_time);
    if (ctl.status().recovering) r.max_ori_error = std::max(r.max_ori_error, ctl.status().orientation_error);
    if (r.t_stand < 0.0 && ctl.status().recoveries > 0 && !ctl.status().recovering) r.t_stand = t;
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (sim.groundTruth().q(2) < 0.5) {
      r.fell = true;
      break;
    }
  }
  r.recoveries = ctl.status().recoveries;
  r.steps = ctl.status().steps;
  r.mode = sup.status().mode;
  r.latched = sup.status().latched;
  r.transition = sup.status().transition_time;
  r.planner_mode = ctl.planner().mode();
  std::printf("  [recovery yaw0 %.1f, bound %.1f s] fell %d, recoveries %ld, steps at fault %d -> %d, longest recovery %.3f s (at rest at "
              "%.3f s), max pelvis orientation error during recovery %.3f rad, supervisor %s (latched 0x%x) at %.3f s\n",
              yaw0, max_recovery, r.fell, r.recoveries, r.steps_at_fault, r.steps, r.max_recovery_time, r.t_stand, r.max_ori_error,
              safety::toString(r.mode), r.latched, r.transition);
  return r;
}
}  // namespace

TEST(MpcWbcClosedLoop, PersistentPlanRejectionWhileWalkingEndsInABoundedStandingRecovery) {
  for (double yaw0 : {0.0, 0.6}) {
    const RecoveryRun r = recoveryRun(yaw0, safety::SafetySettings{}.max_recovery);
    EXPECT_FALSE(r.fell) << yaw0;
    EXPECT_EQ(r.recoveries, 1);
    EXPECT_LE(r.steps, r.steps_at_fault + 1);  // at most the step in progress is finished
    EXPECT_LE(r.max_recovery_time, safety::SafetySettings{}.max_recovery);
    EXPECT_LE(r.max_ori_error, 0.05);  // the recovery's heading reference matches the robot's (absolute yaw)
    EXPECT_EQ(r.planner_mode, planning::GaitMode::Stand);
    EXPECT_EQ(r.mode, safety::Mode::Fallback);  // the still missing policy, once at rest: joint hold
    EXPECT_TRUE(r.latched & safety::kPolicyStale);
    EXPECT_FALSE(r.latched & safety::kRecoveryTimeout);
  }
}

TEST(MpcWbcClosedLoop, ARecoveryThatCannotFinishWithinItsBoundIsEscalatedBySupervisor) {
  // max_recovery 0.2 s is deliberately shorter than coming to rest (~0.7 s here): the supervisor must end the
  // recovery itself (kRecoveryTimeout) 0.2 s after it started (the 40 ms grace after the policy expired at 5.1 s).
  const RecoveryRun r = recoveryRun(0.0, 0.2);
  EXPECT_TRUE(r.latched & safety::kRecoveryTimeout);
  EXPECT_TRUE(r.mode == safety::Mode::Fallback || r.mode == safety::Mode::Damping);
  EXPECT_NEAR(r.transition, 5.1 + 0.04 + 0.2, 0.03);
}

// ---- Contact-mode mismatch (review finding 4, D-043) ------------------------------------------------------------
// MPC + WBC on ground truth through the operational loop (supervisor on), with contact faults injected: a premature
// touchdown (declared in the air), a late touchdown (detected 100 ms late), an unexpected contact loss (a stance foot
// lifted by an external force while standing). Every mismatch is handled within its bound, the robot does not fall.
namespace {
struct ContactRun {
  bool fell = false;
  controllers::MpcWbcStatus st;
  safety::Mode mode = safety::Mode::Nominal;
  std::uint32_t latched = 0;
  double x_end = 0.0;
};
template <class Inject>
ContactRun contactRun(planning::GaitMode gait, double duration, bool adaptation, Inject inject) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd qn = q0;
  q0(2) += 0.001;
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  cfg.set("mpc.contact_adaptation", adaptation ? "true" : "false");
  controllers::MpcWbcController ctl(robot, cfg, qn);
  ctl.own_fallback = false;
  ctl.setGait(gait, gait == planning::GaitMode::Walk ? 0.1 : 0.0, 0.0, 0.0);
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max);
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, nullptr, &sup, robot.model().nq, robot.model().nv, robot.kNj);
  common::RobotState st;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  ContactRun r;
  const long n = std::lround(duration / 0.002);
  for (long tick = 0; tick < n; ++tick) {
    const double t = 0.002 * static_cast<double>(tick);
    inject(t, ctl, sim);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));
    loop.tick(t, g.t, sim.observe(), &st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (sim.groundTruth().q(2) < 0.5) {
      r.fell = true;
      break;
    }
  }
  r.st = ctl.status();
  r.mode = sup.status().mode;
  r.latched = sup.status().latched;
  r.x_end = sim.groundTruth().q(0);
  std::printf("  [contact] fell %d, adapted %ld, refused %ld, longest mismatch %.3f s, losses %ld, re-contacts %ld, recoveries %ld, steps %d, "
              "x %.3f m, supervisor %s (0x%x)\n", r.fell, r.st.mismatch_ticks_adapted, r.st.mismatch_refusals, r.st.max_mismatch_time,
              r.st.contact_losses, r.st.recontacts, r.st.recoveries, r.st.steps, r.x_end, safety::toString(r.mode), r.latched);
  return r;
}
}  // namespace

TEST(ContactMismatch, PrematureTouchdownInTheAirIsDetectedAsLostAndReestablished) {
  const ContactRun r = contactRun(planning::GaitMode::Walk, 9.0, true, [](double t, controllers::MpcWbcController& c, sim::Simulator&) {
    if (std::abs(t - 4.0) < 1e-6) c.injectEarlyTouchdown(0);
  });
  EXPECT_FALSE(r.fell);
  EXPECT_EQ(r.st.contact_losses, 1);  // the foot declared down in the air stands higher than the other: lifted
  EXPECT_EQ(r.st.recontacts, 1);
  EXPECT_EQ(r.st.recoveries, 0);
  EXPECT_EQ(r.mode, safety::Mode::Nominal);
  EXPECT_GE(r.st.steps, 6);  // the walk continues
}

TEST(ContactMismatch, LateTouchdownWithinTheBoundIsAdaptedAndTheWalkContinues) {
  const ContactRun r = contactRun(planning::GaitMode::Walk, 9.0, true, [](double t, controllers::MpcWbcController& c, sim::Simulator&) {
    if (std::abs(t - 4.0) < 1e-6) c.injectTouchdownDelay(0, 0.10);
  });
  EXPECT_FALSE(r.fell);
  EXPECT_GT(r.st.max_mismatch_time, 0.08);   // the policy expected the contact the WBC did not have ...
  EXPECT_LE(r.st.max_mismatch_time, 0.32);   // ... within the type-A bound
  EXPECT_EQ(r.st.mismatch_refusals, 0);
  EXPECT_EQ(r.st.recoveries, 0);
  EXPECT_EQ(r.mode, safety::Mode::Nominal);
  EXPECT_GE(r.st.steps, 6);
}

TEST(ContactMismatch, UnexpectedContactLossIsRecoveredWhereThePreReviewControllerFell) {
  auto lift = [](double t, controllers::MpcWbcController&, sim::Simulator& s) {
    Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero();
    if (t >= 3.0 && t < 3.15) w(2) = 180.0;  // [N] upward on the left ankle: the foot lifts ~6 cm
    s.setExternalWrench("left_ankle_roll_link", w);
  };
  const ContactRun on = contactRun(planning::GaitMode::Stand, 6.0, true, lift);
  EXPECT_FALSE(on.fell);
  EXPECT_EQ(on.st.contact_losses, 1);
  EXPECT_EQ(on.st.recontacts, 1);
  EXPECT_EQ(on.mode, safety::Mode::Nominal);  // reported as a bounded recovery, not a stale policy
  const ContactRun off = contactRun(planning::GaitMode::Stand, 6.0, false, lift);  // pre-review: counting only
  EXPECT_TRUE(off.fell || off.mode == safety::Mode::Damping);
}

// ---- Recovery stepping (review finding 10, D-044) ---------------------------------------------------------------
namespace {
bool standingPushSurvived(double fx, bool stepping, long* steps) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd qn = q0;
  q0(2) += 0.001;
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  cfg.set("recovery.enabled", stepping ? "true" : "false");
  controllers::MpcWbcController ctl(robot, cfg, qn);
  ctl.own_fallback = false;
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max);
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, nullptr, &sup, robot.model().nq, robot.model().nv, robot.kNj);
  common::RobotState st;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  for (long tick = 0; tick < 3000; ++tick) {  // 6 s; push 0.2 s at t = 2 s
    const double t = 0.002 * static_cast<double>(tick);
    Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero();
    if (t >= 2.0 && t < 2.2) w(0) = fx;
    sim.setExternalWrench("pelvis", w);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));
    loop.tick(t, g.t, sim.observe(), &st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (sim.groundTruth().q(2) < 0.5) {
      *steps = ctl.status().recovery_steps;
      return false;
    }
  }
  *steps = ctl.status().recovery_steps;
  return true;
}
}  // namespace

TEST(RecoveryStepping, ABackwardPushBeyondTheNoStepThresholdIsCapturedByAStep) {
  // 11.5 N s backward (bisected thresholds, D-044: no step 10.0 N s, WBC only 10.3, with the recovery step 11.9).
  long steps_on = 0, steps_off = 0;
  const bool on = standingPushSurvived(-57.5, true, &steps_on);
  const bool off = standingPushSurvived(-57.5, false, &steps_off);
  std::printf("  [recovery step] 11.5 N s backward: with stepping %s (%ld steps), without %s\n", on ? "stands" : "FALLS", steps_on,
              off ? "stands" : "FALLS");
  EXPECT_TRUE(on);
  EXPECT_GE(steps_on, 1);
  EXPECT_FALSE(off);
}

TEST(RecoveryStepping, NoStepIsTakenStandingUndisturbedOrAfterASmallPush) {
  long steps = 0;
  EXPECT_TRUE(standingPushSurvived(0.0, true, &steps));
  EXPECT_EQ(steps, 0);
  EXPECT_TRUE(standingPushSurvived(30.0, true, &steps));  // 6 N s: the ankle strategy suffices
  EXPECT_EQ(steps, 0);
}

// Review finding 9 (D-046): with biased, noisy sensors (KF in the loop) the estimated swing-sole height can stay a few
// millimetres above the ground after a real touchdown; the 1.5 mm criterion alone missed it and the robot fell (the
// sensor-bias sweep, seed 6). Once the touchdown is late, a 5 mm criterion detects it (mpc.late_touchdown_height).
TEST(ContactMismatch, LateTouchdownIsDetectedOnABiasedEstimate) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  sim::SimulatorOptions so;
  so.seed = 6;
  so.noise_q = 0.002;
  so.noise_dq = 0.04;
  so.noise_gyro = 0.01;
  so.noise_accel = 0.1;
  so.noise_orientation = 0.004;
  so.bias_q = 0.002;
  so.bias_gyro = 0.005;
  so.bias_accel = 0.05;
  so.bias_orientation = 0.005;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, so);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd qn = q0;
  q0(2) += sim_cfg.getDouble("standing.clearance");
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  controllers::MpcWbcController ctl(robot, cfg, qn);
  ctl.own_fallback = false;
  ctl.setGait(planning::GaitMode::Walk, 0.1, 0.0, 0.0);
  estimation::KinematicKf kf(robot);
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max);
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, &kf, &sup, robot.model().nq, robot.model().nv, robot.kNj);
  auto g = sim.groundTruth();
  kf.reset(g.q.head<3>(), Eigen::Quaterniond(g.q(6), g.q(3), g.q(4), g.q(5)).toRotationMatrix() * g.v.head<3>(), sim.observe());
  ctl.initialize(kf.state());
  common::MotorCommand cmd;
  cmd.resize(23);
  bool fell = false;
  for (long tick = 0; tick < 3500; ++tick) {  // 7 s
    const double t = 0.002 * static_cast<double>(tick);
    loop.tick(t, sim.groundTruth().t, sim.observe(), nullptr, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (sim.groundTruth().q(2) < 0.5) {
      fell = true;
      break;
    }
  }
  std::printf("  [biased KF] fell %d, steps %d, supervisor %s\n", fell, ctl.status().steps, safety::toString(sup.status().mode));
  EXPECT_FALSE(fell);
  EXPECT_GE(ctl.status().steps, 4);  // lift-offs from 2 s, one step per 1.1 s cycle
}

// ---- IMU-bias instability (D-047), bias-aware EKF (D-048), standing re-anchor (D-049) -------------------------------
namespace {
struct BiasRun {
  bool fell = false;
  double max_tilt = 0.0;
  int steps = 0;
};
// MPC + weighted WBC with the supervisor. estimator: "gt" (ground truth, optionally with a consistent horizontal position
// and velocity drift of the estimate), "kf" or "ekf". The pelvis tilt is ground truth (before any fall).
BiasRun runBiased(const std::string& estimator, const sim::SimulatorOptions& so, planning::GaitMode mode, double vx, double duration,
                  double reanchor_tau, const Eigen::Vector2d& drift = Eigen::Vector2d::Zero(), int mpc_iterations = 0) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, so);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd qn = q0;
  q0(2) += sim_cfg.getDouble("standing.clearance");
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  cfg.set("mpc.standing_reanchor_tau", std::to_string(reanchor_tau));
  if (mpc_iterations > 0) cfg.set("mpc.iterations", std::to_string(mpc_iterations));  // 0: the shipped configuration
  controllers::MpcWbcController ctl(robot, cfg, qn);
  ctl.own_fallback = false;
  ctl.setGait(mode, vx, 0.0, 0.0);
  estimation::KinematicKf kf(robot);
  estimation::ErrorStateEkf ekf(robot);
  estimation::StateEstimator* est = estimator == "kf" ? static_cast<estimation::StateEstimator*>(&kf)
                                  : estimator == "ekf" ? static_cast<estimation::StateEstimator*>(&ekf) : nullptr;
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max);
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, est, &sup, robot.model().nq, robot.model().nv, robot.kNj);
  auto g = sim.groundTruth();
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  st.q = g.q;
  st.v = g.v;
  if (est) est->reset(g.q.head<3>(), Eigen::Quaterniond(g.q(6), g.q(3), g.q(4), g.q(5)).toRotationMatrix() * g.v.head<3>(), sim.observe());
  ctl.initialize(est ? est->state() : st);
  common::MotorCommand cmd;
  cmd.resize(23);
  BiasRun r;
  for (long tick = 0; tick < std::lround(duration / 0.002); ++tick) {
    const double t = 0.002 * static_cast<double>(tick);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));
    const Eigen::Matrix3d R = Eigen::Quaterniond(g.q(6), g.q(3), g.q(4), g.q(5)).toRotationMatrix();
    st.q.head<2>() += drift * g.t;                                  // a drifting position estimate ...
    st.v.head<3>() += R.transpose() * Eigen::Vector3d(drift.x(), drift.y(), 0.0);  // ... with its velocity bias
    loop.tick(t, g.t, sim.observe(), &st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    const auto gn = sim.groundTruth();
    if (gn.q(2) < 0.5) {
      r.fell = true;
      break;
    }
    const Eigen::Quaterniond qt(gn.q(6), gn.q(3), gn.q(4), gn.q(5));
    r.max_tilt = std::max(r.max_tilt, std::acos(std::clamp(qt.normalized().toRotationMatrix()(2, 2), -1.0, 1.0)));
  }
  r.steps = ctl.status().steps;
  std::printf("  [%s, re-anchor %.1f s, drift (%.4f, %.4f)] fell %d, max tilt %.3f rad, steps %d, supervisor %s\n", estimator.c_str(), reanchor_tau,
              drift.x(), drift.y(), r.fell, r.max_tilt, r.steps, safety::toString(sup.status().mode));
  return r;
}
}  // namespace

// D-049: a consistent 3.8 mm/s drift of the horizontal position estimate (what a 0.005 rad/s pitch-rate gyro bias gives
// the baseline KF) tips the standing robot when the stance references stay where they were captured: the controller moves
// the true CoM against the drift. Re-anchoring the common-mode sole displacement keeps it upright.
TEST(StandingReanchor, ADriftingPositionEstimateNoLongerTipsTheStandingRobot) {
  const Eigen::Vector2d drift(0.0038, 0.0);
  const BiasRun off = runBiased("gt", sim::SimulatorOptions{}, planning::GaitMode::Stand, 0.0, 16.0, 0.0, drift);
  const BiasRun on = runBiased("gt", sim::SimulatorOptions{}, planning::GaitMode::Stand, 0.0, 16.0, 1.0, drift);
  EXPECT_TRUE(off.fell || off.max_tilt > 0.3);
  EXPECT_FALSE(on.fell);
  EXPECT_LT(on.max_tilt, 0.05);
}

// D-047/D-048: standing on a 0.005 rad/s pitch-rate gyro bias (no noise), re-anchoring off so that the estimator alone is
// tested. The baseline KF's foot-at-rest row turns the bias into a 3.8 mm/s velocity bias and the robot falls; the EKF
// estimates the bias and stands.
TEST(ErrorStateEkfClosedLoop, StandsOnAGyroBiasThatTipsTheBaselineKf) {
  sim::SimulatorOptions so;
  so.bias_gyro_offset = Eigen::Vector3d(0.0, 0.005, 0.0);
  const BiasRun kf = runBiased("kf", so, planning::GaitMode::Stand, 0.0, 16.0, 0.0);
  const BiasRun ekf = runBiased("ekf", so, planning::GaitMode::Stand, 0.0, 16.0, 0.0);
  EXPECT_TRUE(kf.fell || kf.max_tilt > 0.3);
  EXPECT_FALSE(ekf.fell);
  EXPECT_LT(ekf.max_tilt, 0.08);
}

// D-047/D-048: seed 4 of the D-046 sensor axis (twice the nominal noise, constant biases), walking at 0.1 m/s: with RTI-1 the
// KF falls at 6.7 s; the EKF walks on (same seed, noise, biases, references and controller parameters). The comparison is
// pinned to RTI-1, where the KF counterexample was established: with RTI-2 (the default since D-053) the KF survives this
// seed too (tilt 0.19 rad).
TEST(ErrorStateEkfClosedLoop, WalksOnTheSensorBiasSeedThatTheBaselineKfFellOn) {
  sim::SimulatorOptions so;
  so.seed = 4;
  so.noise_q = 0.002;
  so.noise_dq = 0.04;
  so.noise_gyro = 0.01;
  so.noise_accel = 0.1;
  so.noise_orientation = 0.004;
  so.bias_q = 0.002;
  so.bias_gyro = 0.005;
  so.bias_accel = 0.05;
  so.bias_orientation = 0.005;
  const BiasRun kf = runBiased("kf", so, planning::GaitMode::Walk, 0.1, 10.0, 1.0, Eigen::Vector2d::Zero(), 1);
  const BiasRun ekf = runBiased("ekf", so, planning::GaitMode::Walk, 0.1, 10.0, 1.0, Eigen::Vector2d::Zero(), 1);
  EXPECT_TRUE(kf.fell);
  EXPECT_FALSE(ekf.fell);
  EXPECT_GE(ekf.steps, 6);
  EXPECT_LT(ekf.max_tilt, 0.15);
}

// ---- Fault-tolerant observation handling (D-050) ---------------------------------------------------------------------
namespace {
struct PacketRun {
  bool fell = false;
  safety::Mode mode = safety::Mode::Nominal;
  std::uint32_t latched = 0;
  double escalated_at = -1.0, max_tilt = 0.0;
  long bridged = 0, corrupt = 0, repeated = 0, out_of_order = 0;
  double max_gap = 0.0;
  int steps = 0;
};
struct Fault {
  sim::PacketFault kind;
  double t0, duration;
  int period = 10;
};
// MPC + weighted WBC on the EKF, supervisor with bridging on (the simulation configuration), the sensor stream through
// sim::ObservationChannel with the given fault windows.
PacketRun runPackets(planning::GaitMode mode, double vx, double duration, const std::vector<Fault>& faults) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd qn = q0;
  q0(2) += sim_cfg.getDouble("standing.clearance");
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  controllers::MpcWbcController ctl(robot, cfg, qn);
  ctl.own_fallback = false;
  ctl.setGait(mode, vx, 0.0, 0.0);
  estimation::ErrorStateEkf ekf(robot);
  safety::SafetySettings ss;
  ss.bridge_observation_faults = cfg.getBool("safety.bridge_observation_faults");
  ss.max_observation_gap = cfg.getDouble("safety.max_observation_gap");
  safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max, ss);
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, &ekf, &sup, robot.model().nq, robot.model().nv, robot.kNj);
  sim::ObservationChannel channel(robot.kNj);
  for (const auto& f : faults) channel.schedule(f.kind, f.t0, f.duration, f.period);
  auto g = sim.groundTruth();
  ekf.reset(g.q.head<3>(), Eigen::Quaterniond(g.q(6), g.q(3), g.q(4), g.q(5)).toRotationMatrix() * g.v.head<3>(), sim.observe());
  ctl.initialize(ekf.state());
  common::MotorCommand cmd;
  cmd.resize(23);
  PacketRun r;
  for (long tick = 0; tick < std::lround(duration / 0.002); ++tick) {
    const double t = 0.002 * static_cast<double>(tick);
    loop.tick(t, sim.groundTruth().t, channel.deliver(t, sim.observe()), nullptr, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    const auto gn = sim.groundTruth();
    if (gn.q(2) < 0.5) {
      r.fell = true;
      break;
    }
    const Eigen::Quaterniond qt(gn.q(6), gn.q(3), gn.q(4), gn.q(5));
    r.max_tilt = std::max(r.max_tilt, std::acos(std::clamp(qt.normalized().toRotationMatrix()(2, 2), -1.0, 1.0)));
  }
  const auto& s = sup.status();
  r.mode = s.mode;
  r.latched = s.latched;
  r.escalated_at = s.transition_time;
  r.bridged = s.bridged_ticks;
  r.corrupt = s.packets_corrupt;
  r.repeated = s.packets_repeated;
  r.out_of_order = s.packets_out_of_order;
  r.max_gap = s.max_bridged_gap;
  r.steps = ctl.status().steps;
  std::printf("  [packets] fell %d, supervisor %s (latched 0x%x at %.3f s), bridged %ld ticks (corrupt %ld, repeated %ld, out of order %ld), "
              "longest bridged gap %.1f ms, max tilt %.3f, steps %d, EKF extrapolations %ld (refused %ld)\n",
              r.fell, safety::toString(r.mode), r.latched, r.escalated_at, r.bridged, r.corrupt, r.repeated, r.out_of_order, 1e3 * r.max_gap,
              r.max_tilt, r.steps, ekf.status().extrapolations, ekf.status().extrapolation_refusals);
  return r;
}
// Walking at 0.1 m/s: the left foot swings 4.18-4.67 s, double support 4.67-5.27 s, the right foot swings 5.27-5.76 s;
// the pattern repeats every 2.2 s. Phases: mid double support, lift-off, mid swing, just before touchdown.
const double kPhases[4] = {4.95, 5.28, 5.50, 5.74};
}  // namespace

// Owner decision (D-050): a single invalid packet, a few consecutive invalid or missing packets, short reordering and
// sparse intermittent corruption are bridged (Degraded, the controller on the EKF's bounded extrapolation) in every
// walking phase: no escalation, no fall, the walk continues.
TEST(ObservationFaults, ShortFaultsAreBridgedInEveryWalkingPhase) {
  std::vector<Fault> f;
  for (double p : kPhases) {
    f.push_back({sim::PacketFault::Corrupt, p, 0.002});            // an isolated invalid packet
    f.push_back({sim::PacketFault::Corrupt, p + 2.2, 0.008});      // 4 consecutive invalid packets (8 ms)
    f.push_back({sim::PacketFault::Drop, p + 4.4, 0.008});         // 4 missing packets
    f.push_back({sim::PacketFault::Reorder, p + 6.6, 0.02});       // 5 out-of-order packets in 20 ms
  }
  f.push_back({sim::PacketFault::Intermittent, 13.5, 1.0, 10});    // every 10th packet invalid for 1 s
  const PacketRun r = runPackets(planning::GaitMode::Walk, 0.1, 15.0, f);
  EXPECT_FALSE(r.fell);
  EXPECT_LE(static_cast<int>(r.mode), static_cast<int>(safety::Mode::Degraded));
  EXPECT_EQ(r.latched, 0u);
  EXPECT_GE(r.corrupt, 4 + 16 + 50);
  EXPECT_GE(r.repeated, 16);
  EXPECT_GE(r.out_of_order, 16);
  EXPECT_LE(r.max_gap, 0.0101);
  EXPECT_GE(r.steps, 10);
}

TEST(ObservationFaults, ShortFaultsAreBridgedWhileStanding) {
  const PacketRun r = runPackets(planning::GaitMode::Stand, 0.0, 6.0,
                                 {{sim::PacketFault::Corrupt, 2.0, 0.002}, {sim::PacketFault::Corrupt, 2.5, 0.008},
                                  {sim::PacketFault::Drop, 3.0, 0.008}, {sim::PacketFault::Reorder, 3.5, 0.02},
                                  {sim::PacketFault::Intermittent, 4.0, 1.0, 10}});
  EXPECT_FALSE(r.fell);
  EXPECT_EQ(r.latched, 0u);
  EXPECT_LT(r.max_tilt, 0.02);
}

// Beyond the bridge bound (a 50 ms outage: the newest measurement older than 10 ms) the link is lost and the supervisor
// escalates within one tick of the bound: the joint hold from double support (the standing robot stays up), Damping from
// single support. The command is never computed from stale data beyond the bound.
TEST(ObservationFaults, AnOutageBeyondTheBoundEscalatesByContactState) {
  const PacketRun stand = runPackets(planning::GaitMode::Stand, 0.0, 6.0, {{sim::PacketFault::Drop, 3.0, 0.05}});
  EXPECT_EQ(stand.mode, safety::Mode::Fallback);
  EXPECT_TRUE(stand.latched & safety::kSensorLost);
  // The bound is on the newest accepted measurement (about 2 ms old at the onset: sensing and sampling), so the link is
  // lost 8-10 ms into the outage.
  EXPECT_GE(stand.escalated_at, 3.0 + 0.006);
  EXPECT_LE(stand.escalated_at, 3.0 + 0.012);
  EXPECT_FALSE(stand.fell);
  const PacketRun swing = runPackets(planning::GaitMode::Walk, 0.1, 6.0, {{sim::PacketFault::Drop, kPhases[2], 0.05}});
  EXPECT_EQ(swing.mode, safety::Mode::Damping);
  EXPECT_TRUE(swing.latched & safety::kSensorLost);
  EXPECT_GE(swing.escalated_at, kPhases[2] + 0.006);
  EXPECT_LE(swing.escalated_at, kPhases[2] + 0.012);
}

// Repeated invalid packets (every 3rd for 1 s: 33 % of the window) mean an unreliable link: escalated once more than
// max_bad_packets of the last packet_window ticks were bad, although each gap alone is bridgeable.
TEST(ObservationFaults, PersistentIntermittentCorruptionEscalates) {
  const PacketRun r = runPackets(planning::GaitMode::Stand, 0.0, 4.0, {{sim::PacketFault::Intermittent, 2.0, 1.0, 3}});
  EXPECT_EQ(r.mode, safety::Mode::Fallback);
  EXPECT_TRUE(r.latched & safety::kSensorLost);
  EXPECT_GT(r.escalated_at, 2.2);
  EXPECT_LT(r.escalated_at, 2.6);
  EXPECT_FALSE(r.fell);
}

// D-051: a 220 N upward force for 0.15 s on the standing robot's right ankle drives the ankle beyond its range (beyond the
// 0.05 rad margin). The pre-D-051 supervisor damps in single support and the robot falls; with the certified, bounded
// recovery the supervisor degrades, the controller re-establishes the contact and the robot stands (as without a
// supervisor, D-043). Ground truth state.
TEST(JointLimitRecovery, AFootLiftBeyondTheJointRangeIsRecoveredInsteadOfDamped) {
  auto run = [](bool recovery) {
    const std::string desc = HC_G1_DESCRIPTION_DIR;
    static const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
    sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
    const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
    Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                     sim_cfg.getDouble("standing.shoulder_roll"));
    const Eigen::VectorXd qn = q0;
    q0(2) += sim_cfg.getDouble("standing.clearance");
    sim.reset(q0, Eigen::VectorXd::Zero(29));
    common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
    cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
    controllers::MpcWbcController ctl(robot, cfg, qn);
    ctl.own_fallback = false;
    ctl.setGait(planning::GaitMode::Stand);
    safety::SafetySettings ss;
    ss.joint_limit_recovery = recovery;
    safety::SafetySupervisor sup(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max, ss);
    controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, nullptr, &sup, robot.model().nq, robot.model().nv, robot.kNj);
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
    double deepest = 0.0;
    for (long tick = 0; tick < 3000; ++tick) {  // 6 s
      const double t = 0.002 * static_cast<double>(tick);
      Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero();
      if (t >= 3.0 && t < 3.15) w(2) = 220.0;
      sim.setExternalWrench("right_ankle_roll_link", w);
      g = sim.groundTruth();
      st.q = g.q;
      st.v = g.v;
      st.t_ns = static_cast<int64_t>(std::llround(g.t * 1e9));
      loop.tick(t, g.t, sim.observe(), &st, cmd);
      sim.setCommand(cmd);
      sim.advance(0.002);
      for (int j = 0; j < 23; ++j)
        deepest = std::max({deepest, g.q(7 + j) - robot.limits().q_max(j), robot.limits().q_min(j) - g.q(7 + j)});
      if (sim.groundTruth().q(2) < 0.5) {
        fell = true;
        break;
      }
    }
    std::printf("  [foot lift 220 N, recovery %d] fell %d, deepest joint overshoot %.3f rad, supervisor %s (latched 0x%x), recoveries %ld "
                "(longest %.3f s)\n",
                recovery, fell, deepest, safety::toString(sup.status().mode), sup.status().latched, sup.status().joint_recoveries,
                sup.status().longest_joint_recovery);
    return std::make_pair(fell, sup.status());
  };
  const auto with = run(true), without = run(false);
  EXPECT_FALSE(with.first);
  EXPECT_LE(static_cast<int>(with.second.mode), static_cast<int>(safety::Mode::Degraded));
  EXPECT_GE(with.second.joint_recoveries, 1);
  EXPECT_LE(with.second.longest_joint_recovery, 0.5);
  EXPECT_TRUE(without.first || without.second.mode == safety::Mode::Damping);
}
