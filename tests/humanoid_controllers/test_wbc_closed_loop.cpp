// Closed-loop regression on the MuJoCo plant (ground-truth state): the WBC demos must keep working while
// the MPC integration changes the controller code. Weighted stand and one step; hierarchical stand.
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_controllers/wbc_demo_controller.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <gtest/gtest.h>

#include <cmath>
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
