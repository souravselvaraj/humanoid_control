// The posture stage and the single-joint tests of commissioning (humanoid_hw/posture.hpp, D-075), against a plant of independent
// joints (inertia, a constant gravity load, viscous friction, the motor law at 1 kHz, commands every 2 ms). No robot model.
#include "humanoid_hw/posture.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>

using namespace hc;

namespace {
constexpr int kN = 4;
// Independent joints, 1 ms steps. Gravity as on a hanging limb: zero at its rest position (where a limp joint hangs), g sin(q - rest)
// away from it; `load` is an extra external torque (an obstacle).
struct Plant {
  Eigen::VectorXd q = Eigen::VectorXd::Zero(kN), dq = Eigen::VectorXd::Zero(kN), load = Eigen::VectorXd::Zero(kN), torque = Eigen::VectorXd::Zero(kN);
  Eigen::VectorXd gravity = Eigen::VectorXd::Zero(kN), rest = Eigen::VectorXd::Zero(kN);
  double inertia = 0.2, friction = 0.5;
  void step(const common::MotorCommand& c, double dt) {
    torque = c.tau_ff + c.kp.cwiseProduct(c.q_des - q) + c.kd.cwiseProduct(c.dq_des - dq);
    const Eigen::VectorXd g = gravity.cwiseProduct((q - rest).array().sin().matrix());
    dq += dt / inertia * (torque - g - load - friction * dq);
    q += dt * dq;
  }
};
hw::PostureSettings settings() {
  hw::PostureSettings s;
  s.kp = Eigen::VectorXd::Constant(kN, 60.0);
  s.kd = Eigen::VectorXd::Constant(kN, 2.0);
  s.tau_max = Eigen::VectorXd::Constant(kN, 20.0);
  s.target = (Eigen::VectorXd(kN) << 0.4, -0.3, 0.0, 0.8).finished();
  s.hold_s = 3.0;
  return s;
}
common::JointState state(const Plant& p) {
  common::JointState j;
  j.q = p.q, j.dq = p.dq, j.tau = p.torque;
  return j;
}
struct Outcome {
  double max_step = 0.0, max_dq_ref = 0.0, t_hold = -1.0;
  int ticks = 0;
};
// Runs a session against the plant until it ends or `seconds` pass; `before` may change the plant or the state given.
template <class Before>
Outcome run(hw::PostureSession& s, Plant& p, double seconds, Before before) {
  common::MotorCommand c;
  c.resize(kN);
  Outcome r;
  Eigen::VectorXd last = Eigen::VectorXd::Zero(kN);
  for (int k = 0; k * 0.002 < seconds && s.phase() != hw::PosturePhase::Ended; ++k) {
    const double t = 10.0 + k * 0.002;  // any start time
    bool have = true, fault = false;
    double age = 0.001;
    before(t, p, have, age, fault);
    s.tick(t, have, age, fault, state(p), c);
    for (int i = 0; i < 2; ++i) p.step(c, 0.001);
    if (k > 0) r.max_step = std::max(r.max_step, (p.torque - last).cwiseAbs().maxCoeff());
    last = p.torque;
    r.max_dq_ref = std::max(r.max_dq_ref, c.dq_des.cwiseAbs().maxCoeff());
    if (s.phase() == hw::PosturePhase::Hold && r.t_hold < 0.0) r.t_hold = t - 10.0;
    ++r.ticks;
  }
  return r;
}
auto nothing = [](double, Plant&, bool&, double&, bool&) {};
}  // namespace

TEST(Posture, TheReferenceKeepsItsBounds) {
  const Eigen::VectorXd q0 = (Eigen::VectorXd(3) << 0.0, 1.0, -0.2).finished(), q1 = (Eigen::VectorXd(3) << 0.5, 0.0, -0.2).finished();
  const hw::PostureReference r(q0, q1, 0.25, 0.5);
  EXPECT_NEAR(r.duration(), 1.875 * 1.0 / 0.25, 1e-12);  // the joint that travels 1 rad, by its speed bound
  Eigen::VectorXd q, dq, q_prev, dq_prev;
  double v = 0.0, a = 0.0;
  for (double tau = 0.0; tau <= r.duration() + 1e-9; tau += 0.001) {
    r.at(tau, q, dq);
    v = std::max(v, dq.cwiseAbs().maxCoeff());
    if (tau > 0.0) a = std::max(a, (dq - dq_prev).cwiseAbs().maxCoeff() / 0.001);
    dq_prev = dq;
  }
  EXPECT_LE(v, 0.25 + 1e-9);
  EXPECT_LE(a, 0.5 + 1e-3);
  r.at(0.0, q, dq);
  EXPECT_TRUE(q.isApprox(q0));
  EXPECT_LT(dq.norm(), 1e-12);
  r.at(r.duration(), q, dq);
  EXPECT_TRUE(q.isApprox(q1));
  EXPECT_LT(dq.norm(), 1e-12);
}

TEST(Posture, RampMoveHoldWithoutAJump) {
  Plant p;
  p.gravity << 6.0, -4.0, 0.0, 10.0;  // three joints carry a limb
  p.q << 0.05, 0.1, 0.0, 0.2;
  p.rest = p.q;  // hanging limp at the start
  hw::PostureSession s(settings(), p.q);
  const Outcome r = run(s, p, 30.0, nothing);
  EXPECT_FALSE(s.aborted()) << s.reason();
  EXPECT_EQ(s.phase(), hw::PosturePhase::Ended);
  EXPECT_STREQ(s.reason(), "the hold time is over");
  EXPECT_GT(r.t_hold, settings().ramp_s);
  EXPECT_LE(r.max_dq_ref, settings().v_ref_max + 1e-9);
  // The torque changes by little per 2 ms anywhere: the gains rise slowly, the reference is smooth.
  EXPECT_LT(r.max_step, 0.5);
  // The hold's error: what gravity asks of the gain (no feedforward), kp e = g sin(q - rest).
  for (int j = 0; j < kN; ++j) EXPECT_NEAR(60.0 * (settings().target(j) - p.q(j)), p.gravity(j) * std::sin(p.q(j) - p.rest(j)), 0.05) << j;
}

TEST(Posture, TheReferenceWaitsForALaggingJoint) {
  Plant p;
  hw::PostureSession s(settings(), p.q);
  // Joint 3 meets an obstacle during part of the move: a load against its motion rising to 8 N m in 0.2 s and held 1 s, i.e.
  // 0.13 rad behind at kp 60 once settled; while it builds up the joint falls behind and the reference waits.
  double worst = 0.0;
  const Outcome r = run(s, p, 14.0, [&](double t, Plant& pl, bool&, double&, bool&) {
    const double u = t - 10.0 - 3.0;
    pl.load(3) = 8.0 * std::clamp(std::min(u / 0.2, (1.4 - u) / 0.2), 0.0, 1.0);  // in over 0.2 s, out over 0.2 s (a sudden release
                                                                                    // springs the joint past v_abort: a fault, rightly)
    worst = std::max(worst, s.maxError());
  });
  EXPECT_FALSE(s.aborted()) << s.reason();
  EXPECT_LT(worst, settings().e_abort);
  EXPECT_GT(r.t_hold, hw::PostureReference(Eigen::VectorXd::Zero(kN), settings().target, 0.25, 0.5).duration() + settings().ramp_s);  // later than without the obstacle
}

TEST(Posture, EveryFaultEndsInDampingThenTheEnd) {
  struct Case {
    const char* name;
    std::function<void(double, Plant&, bool&, double&, bool&)> fault;
  };
  const Case cases[] = {
      {"no fresh state", [](double t, Plant&, bool& have, double&, bool&) { have = !(t - 10.0 > 3.0); }},
      {"no fresh state", [](double t, Plant&, bool&, double& age, bool&) { age = t - 10.0 > 3.0 ? 0.02 : 0.001; }},
      {"a motor reports a fault code", [](double t, Plant&, bool&, double&, bool& f) { f = t - 10.0 > 3.0; }},
      // a load that grows over 2 s (a step of 40 N m would trip the torque-rate check first)
      {"a joint is too far from its reference", [](double t, Plant& p, bool&, double&, bool&) { p.load(1) = 40.0 * std::clamp((t - 13.0) / 2.0, 0.0, 1.0); }},
      {"a joint moves too fast", [](double t, Plant& p, bool&, double&, bool&) { if (std::abs(t - 13.0) < 1e-6) p.dq(2) = 3.0; }},
  };
  for (const Case& c : cases) {
    Plant p;
    hw::PostureSession s(settings(), p.q);
    common::MotorCommand cmd;
    cmd.resize(kN);
    double t_fault = -1.0, t_end = -1.0;
    bool damping_only = true;
    for (int k = 0; k < 5000 && s.phase() != hw::PosturePhase::Ended; ++k) {
      const double t = 10.0 + k * 0.002;
      bool have = true, f = false;
      double age = 0.001;
      c.fault(t, p, have, age, f);
      s.tick(t, have, age, f, state(p), cmd);
      if (s.phase() == hw::PosturePhase::Damping && t_fault < 0.0) t_fault = t;
      if (t_fault >= 0.0) damping_only = damping_only && cmd.kp.isZero() && cmd.tau_ff.isZero() && cmd.dq_des.isZero() && (cmd.kd.array() == 1.0).all();
      if (s.phase() == hw::PosturePhase::Ended) t_end = t;
      for (int i = 0; i < 2; ++i) p.step(cmd, 0.001);
    }
    EXPECT_TRUE(s.aborted()) << c.name;
    EXPECT_STREQ(s.reason(), c.name);
    EXPECT_TRUE(damping_only) << c.name;
    EXPECT_NEAR(t_end - t_fault, settings().abort_damping_s, 0.003) << c.name;
  }
}

TEST(Posture, RefusesWhatItCannotDoSafely) {
  hw::PostureSettings s = settings();
  EXPECT_THROW(hw::PostureSession(s, (Eigen::VectorXd(kN) << 0, 0, 0, 2.5).finished()), std::invalid_argument);  // 1.7 rad to travel
  s.kp(0) = 151.0;
  EXPECT_THROW(hw::validatePostureSettings(s, kN), std::invalid_argument);
  s = settings();
  s.kd(2) = 0.0;
  EXPECT_THROW(hw::validatePostureSettings(s, kN), std::invalid_argument);
  s = settings();
  s.e_abort = s.e_pause;
  EXPECT_THROW(hw::validatePostureSettings(s, kN), std::invalid_argument);
  s = settings();
  EXPECT_THROW(hw::validatePostureSettings(s, kN + 1), std::invalid_argument);
}

TEST(Posture, AJointTestCommandsOneJointAndDampsTheRest) {
  for (auto kind : {hw::JointTestSettings::Kind::Pulse, hw::JointTestSettings::Kind::Step}) {
    Plant p;
    hw::JointTestSettings s;
    s.kind = kind;
    s.joint = 2;
    hw::JointTestSession t(s, p.q);
    common::MotorCommand c;
    c.resize(kN);
    double peak = 0.0;
    bool others_damped = true;
    int k = 0;
    for (; k < 5000 && t.phase() != hw::PosturePhase::Ended; ++k) {
      t.tick(1.0 + k * 0.002, true, 0.001, false, state(p), c);
      for (int j = 0; j < kN; ++j)
        if (j != 2) others_damped = others_damped && c.kp(j) == 0.0 && c.tau_ff(j) == 0.0 && c.kd(j) == 1.0;
      peak = std::max(peak, std::abs(p.q(2)));
      for (int i = 0; i < 2; ++i) p.step(c, 0.001);
    }
    EXPECT_FALSE(t.aborted()) << t.reason();
    EXPECT_TRUE(others_damped);
    EXPECT_GT(peak, 0.01);  // it moved
    const double expected = kind == hw::JointTestSettings::Kind::Pulse ? 2 * (s.pulse_s + s.rest_s) : s.rest_s + 2 * s.step_s;
    EXPECT_NEAR(k * 0.002, expected + s.abort_damping_s, 0.01);
  }
  // A joint that moves too far is a fault.
  Plant p;
  p.inertia = 0.002;
  hw::JointTestSettings s;
  s.joint = 0;
  s.amplitude = 1.0;  // about 0.67 rad/s: below v_abort, past max_motion within the pulse
  s.pulse_s = 0.5;
  hw::JointTestSession t(s, p.q);
  common::MotorCommand c;
  c.resize(kN);
  for (int k = 0; k < 2000 && !t.aborted(); ++k) {
    t.tick(1.0 + k * 0.002, true, 0.001, false, state(p), c);
    for (int i = 0; i < 2; ++i) p.step(c, 0.001);
  }
  EXPECT_TRUE(t.aborted());
  EXPECT_STREQ(t.reason(), "the joint moved too far");
  // Another joint than the tested one moving away is a fault too (stage 2b's "another joint reacting").
  Plant q;
  hw::JointTestSettings s2;
  s2.joint = 1;
  hw::JointTestSession t2(s2, q.q);
  bool aborted = false;
  for (int k = 0; k < 2000 && !aborted; ++k) {
    q.load(3) = k > 100 ? -2.0 : 0.0;  // joint 3 is pushed
    t2.tick(1.0 + k * 0.002, true, 0.001, false, state(q), c);
    for (int i = 0; i < 2; ++i) q.step(c, 0.001);
    aborted = t2.aborted();
  }
  EXPECT_TRUE(aborted);
  EXPECT_STREQ(t2.reason(), "another joint moved");
}
