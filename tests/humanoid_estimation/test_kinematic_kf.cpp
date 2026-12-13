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
#include <limits>
#include <vector>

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
    kf.update(sim.observe(), {1.0, 1.0});
    imu_only.update(sim.observe(), {0.0, 0.0});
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
    kf.update(sim.observe(), ctl.contactConfidence());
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

// ---- Robustness (review finding 6, D-040) -------------------------------------------------------------------
namespace {
// Standing under the WBC on ground truth for 1 s; then a recorded window of observations and ground truths.
struct StandingRecord {
  std::vector<common::RobotObservation> obs;
  std::vector<sim::GroundTruth> gt;
};
const StandingRecord& standingRecord() {
  static const StandingRecord rec = [] {
    StandingRecord r;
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
    for (int k = 0; k < 750; ++k) {
      g = sim.groundTruth();
      st.q = g.q;
      st.v = g.v;
      if (k >= 500) {
        r.obs.push_back(sim.observe());
        r.gt.push_back(g);
      }
      ctl.update(0.002 * k, st, cmd);
      sim.setCommand(cmd);
      sim.advance(0.002);
    }
    return r;
  }();
  return rec;
}
estimation::KinematicKf startAt(const StandingRecord& r, estimation::KfSettings s = {}) {
  estimation::KinematicKf kf(robot(), s);
  kf.reset(r.gt[0].q.head<3>(), rot(r.gt[0].q) * r.gt[0].v.head<3>(), r.obs[0]);
  return kf;
}
}  // namespace

TEST(KinematicKf, InvalidRepeatedOrOutOfOrderObservationsAreNotUsedAndDoNotPoisonTheFilter) {
  const auto& r = standingRecord();
  auto kf = startAt(r);
  for (std::size_t k = 1; k < 50; ++k) kf.update(r.obs[k], {1.0, 1.0});
  const common::RobotState before = kf.state();
  common::RobotObservation bad = r.obs[50];
  bad.joints.dq(3) = std::numeric_limits<double>::quiet_NaN();
  kf.update(bad, {1.0, 1.0});
  EXPECT_STREQ(kf.status().rejected, "invalid observation");
  EXPECT_EQ(kf.state().t_ns, before.t_ns);  // the state keeps the time stamp of its last accepted observation
  EXPECT_TRUE(kf.state().q.isApprox(before.q, 0.0));
  EXPECT_TRUE(kf.state().valid);
  kf.update(r.obs[49], {1.0, 1.0});  // older than the last accepted one
  EXPECT_STREQ(kf.status().rejected, "non-increasing time stamp");
  kf.update(r.obs[50], {1.0, 1.0});  // the next valid observation is used: nothing was poisoned
  EXPECT_STREQ(kf.status().rejected, "");
  EXPECT_EQ(kf.state().t_ns, r.obs[50].t_ns);
  EXPECT_TRUE(kf.state().q.allFinite() && kf.state().v.allFinite());
  EXPECT_LE((kf.state().q.head<3>() - r.gt[50].q.head<3>()).norm(), 3e-3);
  EXPECT_EQ(kf.status().rejected_count, 2);
}

TEST(KinematicKf, PredictionIntervalComesFromTheTimeStampsAndAGapInvalidatesTheEstimate) {
  const auto& r = standingRecord();
  auto kf = startAt(r);
  for (std::size_t k = 1; k < 100; k += 2) kf.update(r.obs[k], {1.0, 1.0});  // every other observation: 4 ms intervals
  EXPECT_EQ(kf.status().rejected_count, 0);
  EXPECT_TRUE(kf.state().valid);
  EXPECT_LE((kf.state().q.head<3>() - r.gt[99].q.head<3>()).norm(), 3e-3);
  kf.update(r.obs[120], {1.0, 1.0});  // 42 ms gap > max_dt (20 ms)
  EXPECT_STREQ(kf.status().rejected, "observation gap");
  EXPECT_FALSE(kf.state().valid);
  kf.update(r.obs[121], {1.0, 1.0});
  EXPECT_FALSE(kf.state().valid);  // invalid until re-initialized
  kf.reset(r.gt[121].q.head<3>(), rot(r.gt[121].q) * r.gt[121].v.head<3>(), r.obs[121]);
  EXPECT_TRUE(kf.state().valid);
}

TEST(KinematicKf, InnovationGateRejectsAFootTheKinematicsContradict) {
  // An encoder fault on the left knee (+0.3 rad for 50 ms) while the left foot is claimed in contact: its kinematic
  // foot position is centimetres off. With the gate the left foot's block is rejected (the right foot carries the
  // estimate); without it the fault pulls the base estimate.
  const auto& r = standingRecord();
  int knee = -1;
  for (int j = 0; j < 23; ++j)
    if (robot().jointNames()[static_cast<std::size_t>(j)] == "left_knee_joint") knee = j;
  ASSERT_GE(knee, 0);
  double err[2] = {0.0, 0.0};
  long gated = 0;
  for (int gate = 0; gate < 2; ++gate) {
    estimation::KfSettings s;
    if (!gate) s.gate_chi2 = std::numeric_limits<double>::infinity();
    auto kf = startAt(r, s);
    for (std::size_t k = 1; k < 200; ++k) {
      common::RobotObservation o = r.obs[k];
      if (k >= 100 && k < 125) o.joints.q(knee) += 0.3;
      kf.update(o, {1.0, 1.0});
      err[gate] = std::max(err[gate], (kf.state().q.head<3>() - r.gt[k].q.head<3>()).norm());
    }
    if (gate) gated = kf.status().gated[0];
    EXPECT_EQ(kf.status().gated[1], 0);
  }
  std::printf("  [gate] base position error max: %.1f mm with the gate (left foot gated %ld ticks), %.1f mm without\n", 1e3 * err[1], gated,
              1e3 * err[0]);
  EXPECT_GE(gated, 25);
  EXPECT_LE(err[1], 3e-3);
  EXPECT_GT(err[0], 3.0 * err[1]);
}

TEST(KinematicKf, DecompositionFailureSkipsTheUpdateAndLowConfidenceDownWeightsAFoot) {
  const auto& r = standingRecord();
  auto kf = startAt(r);
  for (std::size_t k = 1; k < 20; ++k) kf.update(r.obs[k], {1.0, 1.0});
  Eigen::Matrix<double, 12, 12> P = -Eigen::Matrix<double, 12, 12>::Identity();  // indefinite: the innovation covariance is too
  kf.injectCovariance(P);
  kf.update(r.obs[20], {1.0, 1.0});
  EXPECT_GE(kf.status().decomposition_failures, 1);
  EXPECT_TRUE(kf.state().q.allFinite());
  // Confidence below min_confidence: the foot is treated as swinging (no measurement from it).
  auto a = startAt(r);
  for (std::size_t k = 1; k < 50; ++k) a.update(r.obs[k], {1.0, 0.05});
  EXPECT_EQ(a.status().nis[1], 0.0);  // right foot not measured
  EXPECT_GT(a.status().nis[0], 0.0);
}
