// Safety supervisor: each injected fault gives the documented transition in the tick it occurs, with the
// documented motor command; non-critical checks degrade and recover; clamps keep the total torque in limits.
#include "humanoid_safety/safety_supervisor.hpp"

#include <Eigen/Geometry>

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <limits>

using namespace hc;
using safety::Mode;

namespace {

constexpr int kNj = 3;

struct Rig {
  Eigen::VectorXd effort = Eigen::VectorXd::Constant(kNj, 50.0), qmin = Eigen::VectorXd::Constant(kNj, -1.0),
                  qmax = Eigen::VectorXd::Constant(kNj, 1.0), vmax = Eigen::VectorXd::Constant(kNj, 10.0);
  safety::SafetySettings settings = [] {
    safety::SafetySettings s;
    s.max_torque_rate = 2000.0;  // 4 N m per 2 ms tick (test value)
    return s;
  }();
  safety::SafetySupervisor sup{effort, qmin, qmax, vmax, settings};
  common::RobotObservation obs;
  common::RobotState st;
  common::MotorCommand cmd;
  safety::ControllerHealth health;
  double t = 1.0;
  Rig() {
    obs.joints.resize(kNj);
    obs.joints.q.setConstant(0.1);
    obs.imu.quat_wxyz << 1, 0, 0, 0;
    obs.imu.gyro.setZero();
    obs.imu.accel << 0, 0, 9.81;
    st.q.setZero(7 + kNj);
    st.q(6) = 1.0;  // identity quaternion (x, y, z, w)
    st.v.setZero(6 + kNj);
    st.valid = true;
    cmd.resize(kNj);
  }
  void tick() {
    obs.t_ns = static_cast<int64_t>(std::llround(t * 1e9));
    st.t_ns = obs.t_ns;
    cmd.tau_ff.setConstant(5.0);
    cmd.kp.setZero();
    cmd.kd.setZero();
    sup.apply(t, obs, st, health, cmd);
    t += 0.002;
  }
  void expectDamping() const {
    EXPECT_EQ(sup.status().mode, Mode::Damping);
    EXPECT_EQ(cmd.tau_ff.norm(), 0.0);
    EXPECT_EQ(cmd.kp.norm(), 0.0);
    EXPECT_DOUBLE_EQ(cmd.kd(0), sup.settings().kd_damp);
  }
};

}  // namespace

TEST(SafetySupervisor, NominalPassesTheCommandThrough) {
  Rig r;
  r.tick();
  EXPECT_EQ(r.sup.status().mode, Mode::Nominal);
  EXPECT_EQ(r.sup.status().faults, 0u);
  EXPECT_DOUBLE_EQ(r.cmd.tau_ff(0), 5.0);
}

TEST(SafetySupervisor, InvalidSensorGoesToDampingInTheSameTick) {
  Rig r;
  r.tick();
  r.obs.joints.dq(1) = std::numeric_limits<double>::quiet_NaN();
  r.tick();
  r.expectDamping();
  EXPECT_TRUE(r.sup.status().latched & safety::kSensorInvalid);
  // Latched: stays in damping after the sensor recovers, until reset().
  r.obs.joints.dq(1) = 0.0;
  r.tick();
  r.expectDamping();
  r.sup.reset();
  r.tick();
  EXPECT_EQ(r.sup.status().mode, Mode::Nominal);
}

TEST(SafetySupervisor, StaleObservationTiltAndInvalidStateGoToDamping) {
  {
    Rig r;
    r.tick();
    r.obs.t_ns = static_cast<int64_t>(std::llround((r.t - 0.02) * 1e9));  // watchdog: 20 ms old
    r.st.t_ns = static_cast<int64_t>(std::llround(r.t * 1e9));
    r.sup.apply(r.t, r.obs, r.st, r.health, r.cmd);
    r.expectDamping();
    EXPECT_TRUE(r.sup.status().faults & safety::kSensorStale);
  }
  {
    Rig r;
    r.st.q.segment<4>(3) << std::sin(0.35), 0, 0, std::cos(0.35);  // 0.7 rad roll (x, y, z, w)
    r.tick();
    r.expectDamping();
    EXPECT_NEAR(r.sup.status().tilt, 0.7, 1e-9);
  }
  {
    Rig r;
    r.st.v(0) = std::numeric_limits<double>::infinity();
    r.tick();
    r.expectDamping();
  }
}

TEST(SafetySupervisor, JointLimitFaultHoldsInDoubleSupportAndDampsInSingleSupport) {
  {
    Rig r;
    r.tick();
    r.obs.joints.q(2) = 1.06;  // beyond q_max + margin (0.05)
    r.tick();
    EXPECT_EQ(r.sup.status().mode, Mode::Fallback);
    EXPECT_DOUBLE_EQ(r.cmd.q_des(2), 1.06);  // the posture at the transition
    EXPECT_DOUBLE_EQ(r.cmd.kp(0), r.sup.settings().kp_hold);
    EXPECT_EQ(r.cmd.tau_ff.norm(), 0.0);
  }
  {
    Rig r;
    r.health.double_support = false;
    r.obs.joints.q(0) = -1.1;
    r.tick();
    r.expectDamping();
  }
  {
    Rig r;  // slightly beyond the limit (within the margin): degraded only, recovers
    r.obs.joints.q(0) = 1.02;
    r.tick();
    EXPECT_EQ(r.sup.status().mode, Mode::Degraded);
    r.obs.joints.q(0) = 0.5;
    r.tick();
    EXPECT_EQ(r.sup.status().mode, Mode::Nominal);
  }
}

TEST(SafetySupervisor, ControllerFailureStreakAndStalePolicyEscalateAfterTheirLimits) {
  Rig r;
  r.health.ok = false;
  for (int i = 0; i < r.sup.settings().max_controller_failures; ++i) {
    r.tick();
    EXPECT_EQ(r.sup.status().mode, Mode::Degraded) << i;
  }
  r.tick();
  EXPECT_EQ(r.sup.status().mode, Mode::Fallback);
  EXPECT_TRUE(r.sup.status().latched & safety::kControllerFailure);
  Rig s;
  s.health.policy_stale = true;
  for (int i = 0; i < s.sup.settings().max_stale_policy; ++i) s.tick();
  EXPECT_EQ(s.sup.status().mode, Mode::Degraded);
  s.tick();
  EXPECT_EQ(s.sup.status().mode, Mode::Fallback);
}

TEST(SafetySupervisor, ObservationCheckpointRejectsSizesNonFiniteQuaternionAndTimeStamps) {
  // Review finding 3: checkpoint 1 runs before the estimator.
  Rig r;
  r.tick();
  const double now = r.t;
  auto check = [&](const common::RobotObservation& o) { return r.sup.checkObservation(now, o); };
  common::RobotObservation o = r.obs;
  o.t_ns = static_cast<int64_t>(std::llround(now * 1e9));
  EXPECT_EQ(check(o), 0u);
  common::RobotObservation bad = o;
  bad.joints.q.resize(kNj + 1);
  EXPECT_EQ(check(bad), static_cast<std::uint32_t>(safety::kSensorInvalid));
  bad = o;
  bad.joints.dq(0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(check(bad), static_cast<std::uint32_t>(safety::kSensorInvalid));
  bad = o;
  bad.imu.quat_wxyz << 1.0, 0.1, 0.0, 0.0;  // |q| = 1.005
  EXPECT_EQ(check(bad), static_cast<std::uint32_t>(safety::kSensorInvalid));
  bad = o;
  bad.t_ns -= static_cast<int64_t>(0.02e9);  // 20 ms old: watchdog
  EXPECT_EQ(check(bad), static_cast<std::uint32_t>(safety::kSensorStale));
  bad = o;
  bad.t_ns += static_cast<int64_t>(0.01e9);  // from the future
  EXPECT_EQ(check(bad), static_cast<std::uint32_t>(safety::kSensorStale));
  bad = o;
  bad.t_ns = r.obs.t_ns - 1000;  // older than the previous tick's observation (out of order), within the age
  EXPECT_EQ(check(bad), static_cast<std::uint32_t>(safety::kSensorStale));
}

TEST(SafetySupervisor, StateCheckpointRejectsInvalidFlagSizesNonFiniteQuaternionAndAge) {
  // Review finding 3: checkpoint 2 runs before Pinocchio, the MPC and the WBC.
  Rig r;
  const double now = 2.0;
  common::RobotState s = r.st;
  s.t_ns = static_cast<int64_t>(std::llround(now * 1e9));
  EXPECT_EQ(r.sup.checkState(now, s), 0u);
  common::RobotState bad = s;
  bad.valid = false;
  EXPECT_EQ(r.sup.checkState(now, bad), static_cast<std::uint32_t>(safety::kStateInvalid));
  bad = s;
  bad.v.resize(5 + kNj);
  EXPECT_EQ(r.sup.checkState(now, bad), static_cast<std::uint32_t>(safety::kStateInvalid));
  bad = s;
  bad.q(8) = std::numeric_limits<double>::infinity();
  EXPECT_EQ(r.sup.checkState(now, bad), static_cast<std::uint32_t>(safety::kStateInvalid));
  bad = s;
  bad.q(6) = 1.0 + 1e-4;  // base quaternion not unit
  EXPECT_EQ(r.sup.checkState(now, bad), static_cast<std::uint32_t>(safety::kStateInvalid));
  bad = s;
  bad.t_ns -= static_cast<int64_t>(0.02e9);  // estimate 20 ms old (e.g. the estimator stopped accepting observations)
  EXPECT_EQ(r.sup.checkState(now, bad), static_cast<std::uint32_t>(safety::kStateInvalid));
  // In apply(): an invalid state is an emergency, as before.
  r.st.valid = false;
  r.tick();
  r.expectDamping();
  EXPECT_TRUE(r.sup.status().latched & safety::kStateInvalid);
}

TEST(SafetySupervisor, CommandWithInvalidGainsOrSizesIsReplaced) {
  for (int k = 0; k < 4; ++k) {
    Rig r;
    r.tick();
    r.obs.t_ns = static_cast<int64_t>(std::llround(r.t * 1e9));
    r.st.t_ns = r.obs.t_ns;
    r.cmd.tau_ff.setConstant(5.0);
    r.cmd.kp.setZero();
    r.cmd.kd.setZero();
    if (k == 0) r.cmd.kp(1) = -1.0;
    if (k == 1) r.cmd.kd(0) = std::numeric_limits<double>::quiet_NaN();
    if (k == 2) r.cmd.kp(2) = r.sup.settings().kp_max + 1.0;
    if (k == 3) r.cmd.kd.resize(kNj - 1);
    r.sup.apply(r.t, r.obs, r.st, r.health, r.cmd);
    EXPECT_TRUE(r.sup.status().faults & safety::kCommandInvalid) << k;
    EXPECT_EQ(r.sup.status().mode, Mode::Fallback) << k;  // double support: joint hold
    EXPECT_DOUBLE_EQ(r.cmd.kp(1), r.sup.settings().kp_hold);
    EXPECT_EQ(r.cmd.kd.size(), kNj);
  }
}

TEST(SafetySupervisor, PersistentWbcViabilityConflictEscalatesTransientOneDegrades) {
  // Review finding 7: the WBC brakes a joint outside its viable set and reports it. A conflict that the braking
  // resolves within the viability horizon (25 ticks) only degrades; a persistent one is a hold-type fault.
  Rig r;
  r.health.viability_conflicts = 1;
  for (int i = 0; i < r.sup.settings().max_viability_conflict; ++i) {
    r.tick();
    EXPECT_EQ(r.sup.status().mode, Mode::Degraded) << i;
  }
  r.health.viability_conflicts = 0;  // resolved in time
  r.tick();
  EXPECT_EQ(r.sup.status().mode, Mode::Nominal);
  r.health.viability_conflicts = 2;
  for (int i = 0; i <= r.sup.settings().max_viability_conflict; ++i) r.tick();
  EXPECT_EQ(r.sup.status().mode, Mode::Fallback);
  EXPECT_TRUE(r.sup.status().latched & safety::kViabilityConflict);
}

TEST(SafetySupervisor, ARecoveryLongerThanItsBoundEscalates) {
  // D-041: a controller recovering from missing policies is Degraded, for at most max_recovery.
  Rig r;
  r.health.recovering = true;
  const int bound = static_cast<int>(std::lround(r.sup.settings().max_recovery / r.sup.settings().period));
  for (int i = 0; i < bound; ++i) {
    r.tick();
    ASSERT_EQ(r.sup.status().mode, Mode::Degraded) << i;
  }
  r.tick();
  EXPECT_EQ(r.sup.status().mode, Mode::Fallback);  // double support: joint hold
  EXPECT_TRUE(r.sup.status().latched & safety::kRecoveryTimeout);
  Rig s;
  s.health.recovering = true;
  s.health.double_support = false;
  for (int i = 0; i <= bound; ++i) s.tick();
  s.expectDamping();  // single support: a joint hold is not assumed safe
}

TEST(SafetySupervisor, TotalTorqueAndTorqueRateAreLimited) {
  Rig r;
  r.tick();
  // Total motor torque: tau_ff + kp (q_des - q) beyond the effort limit -> tau_ff adjusted, degraded.
  r.obs.t_ns = static_cast<int64_t>(std::llround(r.t * 1e9));
  r.st.t_ns = r.obs.t_ns;
  r.cmd.tau_ff.setConstant(5.0 + 2.0);  // within the rate limit (2000 N m/s * 2 ms = 4 N m per tick)
  r.cmd.kp.setConstant(100.0);
  r.cmd.q_des = r.obs.joints.q.array() + 0.5;  // PD part 50 N m
  r.sup.apply(r.t, r.obs, r.st, r.health, r.cmd);
  EXPECT_EQ(r.sup.status().mode, Mode::Degraded);
  EXPECT_TRUE(r.sup.status().faults & safety::kTorqueClamped);
  for (int j = 0; j < kNj; ++j) EXPECT_NEAR(r.cmd.tau_ff(j) + 100.0 * 0.5, 50.0, 1e-9);
  // Rate: a 40 N m step is limited to 4 N m per tick.
  Rig s;
  s.tick();
  s.obs.t_ns = static_cast<int64_t>(std::llround(s.t * 1e9));
  s.st.t_ns = s.obs.t_ns;
  s.cmd.tau_ff.setConstant(45.0);
  s.cmd.kp.setZero();
  s.cmd.kd.setZero();
  s.sup.apply(s.t, s.obs, s.st, s.health, s.cmd);
  EXPECT_TRUE(s.sup.status().faults & safety::kTorqueRate);
  EXPECT_NEAR(s.cmd.tau_ff(0), 5.0 + 4.0, 1e-12);
}

// D-050: with bridging on, each packet is classified against the newest accepted one; a non-fresh packet within the gap
// and window bounds is Degraded (bridged), beyond them the link is lost (hold-type: Fallback from double support with the
// newest VALID joints as the hold posture, Damping from single support). Without bridging the pre-D-050 behaviour holds
// (InvalidSensorGoesToDampingInTheSameTick).
namespace {
struct LinkRig : Rig {
  LinkRig() {
    settings.bridge_observation_faults = true;
    settings.max_observation_gap = 0.01;
    settings.packet_window = 20;
    settings.max_bad_packets = 4;
    sup = safety::SafetySupervisor(effort, qmin, qmax, vmax, settings);
  }
  // One tick: packet stamped at t (fresh) unless stamp_ns is given; the state refers to now, its measurement to the
  // newest accepted packet (as an extrapolating estimator would report it).
  const safety::ObservationVerdict& link(int64_t stamp_ns = -1) {
    obs.t_ns = stamp_ns >= 0 ? stamp_ns : static_cast<int64_t>(std::llround(t * 1e9));
    const auto& v = sup.assessObservation(t, obs);
    if (v.use_for_estimator) measured_ns = obs.t_ns;
    st.t_ns = static_cast<int64_t>(std::llround(t * 1e9));
    st.measurement_t_ns = measured_ns;
    cmd.tau_ff.setConstant(5.0);
    cmd.kp.setZero();
    cmd.kd.setZero();
    sup.apply(t, obs, st, health, cmd);
    t += 0.002;
    return v;
  }
  int64_t measured_ns = 0;
};
}  // namespace

TEST(SafetySupervisor, ObservationLinkBridgesWithinItsBoundsAndEscalatesBeyond) {
  {  // classes, bridging, recovery to Nominal
    LinkRig r;
    EXPECT_EQ(r.link().packet, safety::PacketClass::Fresh);
    const int64_t last = r.measured_ns;
    r.obs.joints.dq(1) = std::numeric_limits<double>::quiet_NaN();
    auto v = r.link();
    EXPECT_EQ(v.packet, safety::PacketClass::Corrupt);
    EXPECT_TRUE(v.bridge);
    EXPECT_EQ(r.sup.status().mode, Mode::Degraded);
    EXPECT_DOUBLE_EQ(r.cmd.tau_ff(0), 5.0);  // the controller's command passes (bridged)
    r.obs.joints.dq(1) = 0.0;
    EXPECT_EQ(r.link(last).packet, safety::PacketClass::Repeated);
    EXPECT_EQ(r.link(last - 1000).packet, safety::PacketClass::OutOfOrder);
    EXPECT_EQ(r.link().packet, safety::PacketClass::Fresh);
    EXPECT_EQ(r.sup.status().mode, Mode::Nominal);
    EXPECT_EQ(r.sup.status().latched, 0u);
  }
  {  // A valid packet newer than the last accepted one but older than max_observation_age is late: the estimator uses it.
     // With the gap bound equal to that age (10 ms) its data are beyond the bridge bound as well: the link is lost.
    LinkRig r;
    r.link();
    const int64_t t0 = r.measured_ns;
    r.t += 0.012;
    const auto& v = r.link(t0 + 1000000);
    EXPECT_EQ(v.packet, safety::PacketClass::Late);
    EXPECT_TRUE(v.use_for_estimator);
    EXPECT_TRUE(v.lost);
  }
  {  // gap bound: Fallback from double support, holding the newest VALID joints although the current packet is corrupt
    LinkRig r;
    r.obs.joints.q.setConstant(0.2);
    r.link();
    r.obs.joints.q.setConstant(std::numeric_limits<double>::quiet_NaN());
    int ticks = 0;
    while (r.sup.status().mode != Mode::Fallback && ticks < 20) {
      r.link();
      ++ticks;
    }
    EXPECT_EQ(r.sup.status().mode, Mode::Fallback);
    EXPECT_TRUE(r.sup.status().latched & safety::kSensorLost);
    EXPECT_GE(ticks, 5);  // the newest valid measurement ages past 10 ms in the 6th tick (2 ms ticks)
    EXPECT_LE(ticks, 6);
    EXPECT_DOUBLE_EQ(r.cmd.q_des(0), 0.2);
    EXPECT_DOUBLE_EQ(r.cmd.kp(0), r.sup.settings().kp_hold);
  }
  {  // the same in single support: Damping
    LinkRig r;
    r.health.double_support = false;
    r.link();
    r.obs.joints.dq(0) = std::numeric_limits<double>::quiet_NaN();
    for (int k = 0; k < 8; ++k) r.link();
    r.expectDamping();
    EXPECT_TRUE(r.sup.status().latched & safety::kSensorLost);
  }
  {  // window bound: every 3rd packet corrupt -> more than 4 bad in 20 ticks although every gap is bridgeable
    LinkRig r;
    for (int k = 0; k < 30 && r.sup.status().mode != Mode::Fallback; ++k) {
      r.obs.joints.dq(0) = (k % 3 == 2) ? std::numeric_limits<double>::quiet_NaN() : 0.0;
      r.link();
    }
    EXPECT_EQ(r.sup.status().mode, Mode::Fallback);
    EXPECT_TRUE(r.sup.status().latched & safety::kSensorLost);
    EXPECT_LE(r.sup.status().max_bridged_gap, 0.0041);
  }
}

// D-051: a joint beyond its limit by more than position_margin is a recoverable violation (Degraded, kJointRecovery) only
// while every command is certified, the joint stops moving deeper after the brake window, and within the deadline;
// otherwise the pre-D-051 hold-type fault (here single support: Damping). Without recovery: Damping at once.
TEST(SafetySupervisor, JointLimitRecoveryIsCertifiedProgressingAndBounded) {
  auto rig = [](bool recovery) {
    auto r = std::make_unique<Rig>();
    r->settings.joint_limit_recovery = recovery;
    r->sup = safety::SafetySupervisor(r->effort, r->qmin, r->qmax, r->vmax, r->settings);
    r->health.double_support = false;
    return r;
  };
  {  // recoverable: pushed out (outward velocity inside the brake window), then retreating, back inside before the deadline
    auto r = rig(true);
    r->obs.joints.q(0) = 1.08;
    r->obs.joints.dq(0) = 0.5;
    for (int k = 0; k < 20; ++k) r->tick();  // 40 ms < brake window
    EXPECT_EQ(r->sup.status().mode, Mode::Degraded);
    EXPECT_TRUE(r->sup.status().faults & safety::kJointRecovery);
    EXPECT_DOUBLE_EQ(r->cmd.tau_ff(1), 5.0);  // the controller's command passes
    r->obs.joints.dq(0) = -0.5;
    for (int k = 0; k < 50; ++k) r->tick();  // 100 ms retreating
    EXPECT_EQ(r->sup.status().mode, Mode::Degraded);
    r->obs.joints.q(0) = 0.9;
    r->obs.joints.dq(0) = 0.0;
    r->tick();
    EXPECT_EQ(r->sup.status().mode, Mode::Nominal);
    EXPECT_EQ(r->sup.status().latched, 0u);
    EXPECT_EQ(r->sup.status().joint_recoveries, 1);
  }
  {  // still moving outward after the brake window: no progress
    auto r = rig(true);
    r->obs.joints.q(0) = 1.08;
    r->obs.joints.dq(0) = 0.5;
    for (int k = 0; k < 60; ++k) r->tick();
    r->expectDamping();
    EXPECT_TRUE(r->sup.status().latched & safety::kJointPosition);
  }
  {  // an uncertified command during the episode
    auto r = rig(true);
    r->obs.joints.q(0) = 1.08;
    r->tick();
    r->health.ok = false;
    r->tick();
    r->expectDamping();
  }
  {  // the deadline (0.5 s) with the joint resting beyond the margin
    auto r = rig(true);
    r->obs.joints.q(0) = 1.08;
    r->obs.joints.dq(0) = 0.0;
    int ticks = 0;
    while (r->sup.status().mode != Mode::Damping && ticks < 400) {
      r->tick();
      ++ticks;
    }
    EXPECT_GE(ticks, 250);
    EXPECT_LE(ticks, 252);
  }
  {  // without recovery (the pre-D-051 behaviour): Damping at once
    auto r = rig(false);
    r->obs.joints.q(0) = 1.08;
    r->tick();
    r->expectDamping();
  }
}

// D-050/D-051 corrections: (a) on a bridged tick with a corrupt packet the total-torque limit is applied with the state's
// joints (never skipped, never NaN); (b) in Fallback with no usable state the tilt comes from a valid packet's IMU
// quaternion; (c) a joint beyond its velocity limit under the hold escalates to Damping; (d) a violation deeper than
// joint_recovery_max_depth is severe at once.
TEST(SafetySupervisor, BridgedClampFallbackTiltVelocityAndDepthCeiling) {
  {  // (a) (the torque-rate limit made non-binding so that the effort clamp acts)
    LinkRig r;
    r.settings.max_torque_rate = 1e9;
    r.sup = safety::SafetySupervisor(r.effort, r.qmin, r.qmax, r.vmax, r.settings);
    r.link();
    r.obs.joints.dq(0) = std::numeric_limits<double>::quiet_NaN();
    r.obs.t_ns = static_cast<int64_t>(std::llround(r.t * 1e9));
    r.sup.assessObservation(r.t, r.obs);
    r.st.t_ns = r.obs.t_ns;
    r.st.measurement_t_ns = r.measured_ns;
    r.cmd.tau_ff.setConstant(80.0);  // beyond the 50 N m effort
    r.cmd.kp.setZero();
    r.cmd.kd.setZero();
    r.sup.apply(r.t, r.obs, r.st, r.health, r.cmd);
    EXPECT_TRUE(r.cmd.tau_ff.allFinite());
    EXPECT_LE(r.cmd.tau_ff.cwiseAbs().maxCoeff(), 50.0 + 1e-12);
    EXPECT_TRUE(r.sup.status().faults & safety::kTorqueClamped);
  }
  {  // (b) Fallback after a lost link, then fresh packets with an invalid state and a tilted IMU
    LinkRig r;
    r.link();
    r.obs.joints.dq(0) = std::numeric_limits<double>::quiet_NaN();
    for (int k = 0; k < 8; ++k) r.link();
    ASSERT_EQ(r.sup.status().mode, Mode::Fallback);
    r.obs.joints.dq(0) = 0.0;
    r.st.valid = false;  // the estimator left invalid by the outage
    const Eigen::Quaterniond tilted(Eigen::AngleAxisd(0.8, Eigen::Vector3d::UnitX()));
    r.obs.imu.quat_wxyz << tilted.w(), tilted.x(), tilted.y(), tilted.z();
    r.link();
    r.expectDamping();
    EXPECT_TRUE(r.sup.status().latched & safety::kBaseTilt);
  }
  {  // (c)
    LinkRig r;
    r.link();
    r.obs.joints.dq(0) = std::numeric_limits<double>::quiet_NaN();
    for (int k = 0; k < 8; ++k) r.link();
    ASSERT_EQ(r.sup.status().mode, Mode::Fallback);
    r.obs.joints.dq(0) = 20.0;  // beyond 1.2 x 10 rad/s
    r.link();
    r.expectDamping();
    EXPECT_TRUE(r.sup.status().latched & safety::kJointVelocity);
  }
  {  // (d)
    Rig r;
    r.settings.joint_limit_recovery = true;
    r.settings.joint_recovery_max_depth = 0.15;
    r.sup = safety::SafetySupervisor(r.effort, r.qmin, r.qmax, r.vmax, r.settings);
    r.health.double_support = false;
    r.obs.joints.q(0) = 1.10;  // 0.10 beyond: recoverable
    r.tick();
    EXPECT_EQ(r.sup.status().mode, Mode::Degraded);
    r.obs.joints.q(0) = 1.20;  // 0.20 beyond the ceiling
    r.tick();
    r.expectDamping();
  }
}
