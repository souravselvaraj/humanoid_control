// Contact-aided KF on the MuJoCo plant (M5): IMU conventions (orientation, gyro frame, specific-force sign
// and frame, IMU offset), and the WBC closed on the estimate (no ground truth in the loop).
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/wbc_demo_controller.hpp"
#include "humanoid_estimation/kinematic_kf.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

using namespace hc;

namespace {

const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  return r;
}

Eigen::Matrix3d rot(const Eigen::VectorXd& q) { return Eigen::Quaterniond(q(6), q(3), q(4), q(5)).toRotationMatrix(); }

struct Errors {
  double pos = 0, vel = 0, ori = 0, ang = 0;
  void add(const common::RobotState& e, const sim::GroundTruth& g) {
    pos = std::max(pos, (e.q.head<3>() - g.q.head<3>()).norm());
    vel = std::max(vel, (rot(e.q) * e.v.head<3>() - rot(g.q) * g.v.head<3>()).norm());
    ori = std::max(ori, Eigen::AngleAxisd(rot(e.q).transpose() * rot(g.q)).angle());
    ang = std::max(ang, (e.v.segment<3>(3) - g.v.segment<3>(3)).norm());
  }
};

}  // namespace

// Standing still under the WBC: orientation and body rate from the IMU match ground truth (no sensor
// noise); with NO contact updates (prediction from the IMU only) the base velocity stays small for 0.5 s,
// which checks the accelerometer's sign, frame and the IMU offset compensation; with contact updates the
// estimate stays within millimetres.
TEST(KinematicKf, ImuConventionsAndStandingAccuracy) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot().model(), robot().limits().effort, sim::SimulatorOptions{});
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot().standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                     sim_cfg.getDouble("standing.shoulder_roll"));
  q0(2) += 0.001;
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  controllers::WbcDemoController ctl(robot(), common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf"),
                                     controllers::Demo::Stand);
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  // Settle on ground truth, then start both filters at the ground-truth state.
  for (double t = 0.0; t < 1.0; t += 0.002) {
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
  estimation::KinematicKf kf(robot()), imu_only(robot());
  g = sim.groundTruth();
  kf.reset(g.q.head<3>(), rot(g.q) * g.v.head<3>(), sim.observe());
  imu_only.reset(g.q.head<3>(), rot(g.q) * g.v.head<3>(), sim.observe());
  Errors e_kf, e_imu;
  for (double t = 1.0; t < 1.5; t += 0.002) {
    g = sim.groundTruth();
    kf.update(sim.observe(), {true, true}, 0.002);
    imu_only.update(sim.observe(), {false, false}, 0.002);
    e_kf.add(kf.state(), g);
    e_imu.add(imu_only.state(), g);
    st = kf.state();  // the controller runs on the estimate
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
  }
  std::printf("  standing: KF pos %.2e m vel %.2e m/s ori %.2e rad gyro %.2e rad/s | IMU-only vel %.2e m/s\n", e_kf.pos, e_kf.vel, e_kf.ori,
              e_kf.ang, e_imu.vel);
  EXPECT_LE(e_kf.ori, 1e-3);        // orientation from the IMU quaternion (wxyz) and its mounting
  EXPECT_LE(e_kf.ang, 0.02);        // gyro in the base frame
  EXPECT_LE(e_imu.vel, 0.05);       // 0.5 s of pure IMU integration at rest: sign, frame and offset right
  EXPECT_LE(e_kf.pos, 0.003);
  EXPECT_LE(e_kf.vel, 0.02);
}

// The WBC squat closed on the estimate (no ground truth in the loop after initialization).
TEST(KinematicKf, WbcSquatOnTheEstimate) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot().model(), robot().limits().effort, sim::SimulatorOptions{});
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot().standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                     sim_cfg.getDouble("standing.shoulder_roll"));
  q0(2) += 0.001;
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  controllers::WbcDemoController ctl(robot(), common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf"),
                                     controllers::Demo::Squat);
  auto g = sim.groundTruth();
  estimation::KinematicKf kf(robot());
  kf.reset(g.q.head<3>(), rot(g.q) * g.v.head<3>(), sim.observe());
  common::RobotState st = kf.state();
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  Errors e;
  bool fell = false;
  for (double t = 0.0; t < 6.0; t += 0.002) {
    const auto& c = ctl.status().contact;
    kf.update(sim.observe(), {c[0], c[1]}, 0.002);
    g = sim.groundTruth();
    if (t > 0.1) e.add(kf.state(), g);  // after the initial 1 mm drop onto the floor
    st = kf.state();
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (sim.groundTruth().q(2) < 0.5) {
      fell = true;
      break;
    }
  }
  std::printf("  squat on the estimate: fell %d, WBC failures %ld | KF pos %.2e m vel %.2e m/s ori %.2e rad\n", fell, ctl.status().wbc_failures,
              e.pos, e.vel, e.ori);
  EXPECT_FALSE(fell);
  EXPECT_EQ(ctl.status().wbc_failures, 0);
  EXPECT_LE(e.pos, 0.01);
  EXPECT_LE(e.vel, 0.05);
}
