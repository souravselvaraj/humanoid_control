// Safety supervisor: each injected fault gives the documented transition in the tick it occurs, with the
// documented motor command; non-critical checks degrade and recover; clamps keep the total torque in limits.
#include "humanoid_safety/safety_supervisor.hpp"

#include <gtest/gtest.h>

#include <cmath>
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
    cmd.resize(kNj);
  }
  void tick() {
    obs.t_ns = static_cast<int64_t>(std::llround(t * 1e9));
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
    r.obs.t_ns -= static_cast<int64_t>(0.02e9);  // watchdog: 20 ms old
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

TEST(SafetySupervisor, TotalTorqueAndTorqueRateAreLimited) {
  Rig r;
  r.tick();
  // Total motor torque: tau_ff + kp (q_des - q) beyond the effort limit -> tau_ff adjusted, degraded.
  r.obs.t_ns = static_cast<int64_t>(std::llround(r.t * 1e9));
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
  s.cmd.tau_ff.setConstant(45.0);
  s.cmd.kp.setZero();
  s.cmd.kd.setZero();
  s.sup.apply(s.t, s.obs, s.st, s.health, s.cmd);
  EXPECT_TRUE(s.sup.status().faults & safety::kTorqueRate);
  EXPECT_NEAR(s.cmd.tau_ff(0), 5.0 + 4.0, 1e-12);
}
