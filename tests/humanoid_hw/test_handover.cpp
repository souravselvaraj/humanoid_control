// The supported start's state table (humanoid_hw/handover.hpp, D-075) and the torque-exact blend of two commands
// (humanoid_common/motor_law.hpp).
#include "humanoid_common/motor_law.hpp"
#include "humanoid_hw/handover.hpp"

#include <gtest/gtest.h>

#include <random>

using namespace hc;

namespace {
hw::HandoverInputs all() {
  hw::HandoverInputs in;
  in.posture_settled = in.start_ok = in.estimator_ok = in.controller_ok = in.feet_loaded = true;
  return in;
}
}  // namespace

TEST(Handover, TheBlendIsTheWeightedSumOfTheTorquesAtEveryState) {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  const int n = 23;
  common::MotorCommand a, b, c;
  a.resize(n), b.resize(n), c.resize(n);
  for (int j = 0; j < n; ++j) {
    a.q_des(j) = u(rng), a.dq_des(j) = u(rng), a.kp(j) = 60.0 + 30.0 * u(rng), a.kd(j) = 2.0 + u(rng), a.tau_ff(j) = 0.0;
    b.q_des(j) = u(rng), b.dq_des(j) = u(rng), b.kp(j) = j % 3 == 0 ? 0.0 : 10.0 + 5.0 * u(rng), b.kd(j) = 1.0 + 0.5 * u(rng), b.tau_ff(j) = 20.0 * u(rng);
  }
  const Eigen::VectorXd big = Eigen::VectorXd::Constant(n, 1e9);
  Eigen::VectorXd ta(n), tb(n), tc(n);
  for (double w : {0.0, 0.1, 0.5, 0.93, 1.0}) {
    common::blendCommands(a, b, w, c);
    for (int k = 0; k < 20; ++k) {
      Eigen::VectorXd q(n), dq(n);
      for (int j = 0; j < n; ++j) q(j) = 2.0 * u(rng), dq(j) = 3.0 * u(rng);
      common::motorTorque(a, q, dq, big, ta);
      common::motorTorque(b, q, dq, big, tb);
      common::motorTorque(c, q, dq, big, tc);
      EXPECT_LT((tc - ((1.0 - w) * ta + w * tb)).cwiseAbs().maxCoeff(), 1e-9) << w;
    }
    for (int j = 0; j < n; ++j) {  // within what the two ask for
      EXPECT_LE(c.kp(j), std::max(a.kp(j), b.kp(j)) + 1e-12);
      EXPECT_GE(c.kp(j), std::min(a.kp(j), b.kp(j)) - 1e-12);
      if (c.kp(j) > 0.0) {
        EXPECT_LE(std::abs(c.q_des(j)), std::max(std::abs(a.q_des(j)), std::abs(b.q_des(j))) + 1e-12);
      }
    }
  }
}

TEST(Handover, ThreeTypedStepsAndNoShortcut) {
  hw::HandoverSession h;
  hw::HandoverInputs in = all();
  double t = 0.0;
  auto tick = [&](const hw::HandoverInputs& x) { t += 0.002; return h.tick(t, x); };
  in.handover = true;  // HANDOVER before anything: ignored
  EXPECT_EQ(tick(in), 0.0);
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Posture);
  in.handover = false;
  in.posture_settled = false;
  in.ground = true;  // GROUND while the posture is not settled: ignored
  tick(in);
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Posture);
  in.posture_settled = true;
  tick(in);
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Shadow);
  EXPECT_TRUE(h.initializeNow());
  in.ground = false;
  tick(in);
  EXPECT_FALSE(h.initializeNow());  // once
  for (int k = 0; k < 900; ++k) tick(in);  // 1.8 s of readiness: not yet
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Shadow);
  for (int k = 0; k < 110; ++k) tick(in);
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Ready);
  in.estimator_ok = false;  // a condition lost while READY: back to the shadow, the 2 s count again
  tick(in);
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Shadow);
  EXPECT_STREQ(h.reason(), "the estimator is not ready");
  in.estimator_ok = true;
  for (int k = 0; k < 1010; ++k) tick(in);
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Ready);
  in.handover = true;
  tick(in);
  in.handover = false;
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Blend);
  double w = 0.0, step = 0.0;
  for (int k = 0; k < 600; ++k) {
    const double v = tick(in);
    step = std::max(step, v - w);
    EXPECT_GE(v, w);
    w = v;
  }
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Controller);
  EXPECT_EQ(w, 1.0);
  EXPECT_LT(step, 0.0031);  // smoothstep over 1 s: at most 1.5 x 2 ms per tick
  in.controller_ok = false;  // from here on the controller's own rules: no return
  EXPECT_EQ(tick(in), 1.0);
}

TEST(Handover, AControllerFailureDuringTheBlendRevertsToThePosture) {
  hw::HandoverSession h;
  hw::HandoverInputs in = all();
  double t = 0.0;
  auto tick = [&](const hw::HandoverInputs& x) { t += 0.002; return h.tick(t, x); };
  in.ground = true;
  tick(in);
  in.ground = false;
  for (int k = 0; k < 1010; ++k) tick(in);
  ASSERT_EQ(h.phase(), hw::HandoverPhase::Ready);
  in.handover = true;
  tick(in);
  in.handover = false;
  double w = 0.0;
  for (int k = 0; k < 250; ++k) w = tick(in);
  EXPECT_GT(w, 0.2);
  in.controller_ok = false;
  double v = tick(in), prev = v;
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Reverting);
  for (int k = 0; k < 200 && h.phase() == hw::HandoverPhase::Reverting; ++k) {
    v = tick(in);
    EXPECT_LE(v, prev);
    EXPECT_GE(prev - v, 0.0);
    prev = v;
  }
  EXPECT_EQ(h.phase(), hw::HandoverPhase::Shadow);
  EXPECT_EQ(v, 0.0);
  EXPECT_EQ(h.reverts(), 1);
}

TEST(Handover, APostureFaultIsDampingFromEveryPhaseBeforeTheController) {
  for (int at : {0, 1, 2, 3}) {  // Posture, Shadow, Ready, Blend
    hw::HandoverSession h;
    hw::HandoverInputs in = all();
    double t = 0.0;
    auto tick = [&](const hw::HandoverInputs& x) { t += 0.002; return h.tick(t, x); };
    if (at >= 1) in.ground = true, tick(in), in.ground = false;
    if (at >= 2) for (int k = 0; k < 1010; ++k) tick(in);
    if (at >= 3) in.handover = true, tick(in), in.handover = false, tick(in);
    in.posture_fault = true;
    EXPECT_EQ(tick(in), 0.0);
    EXPECT_EQ(h.phase(), hw::HandoverPhase::Damping) << at;
    in.posture_ended = true;
    tick(in);
    EXPECT_EQ(h.phase(), hw::HandoverPhase::Ended) << at;
  }
}
