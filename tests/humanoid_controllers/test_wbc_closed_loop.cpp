// Closed-loop regression on the MuJoCo plant (ground-truth state): the WBC demos must keep working while
// the MPC integration changes the controller code. Weighted stand and one step; hierarchical stand.
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_controllers/wbc_demo_controller.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "humanoid_safety/safety_supervisor.hpp"

#include <Eigen/Geometry>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <string>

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
