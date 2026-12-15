// GaitPlanner: schedule, swing kinematics (finite differences), touchdown events, walking footholds,
// stopping, and that sample() is a pure function of the planner state.
#include "humanoid_planning/gait_planner.hpp"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <cmath>

using hc::planning::GaitEvents;
using hc::planning::GaitMode;
using hc::planning::GaitPlanner;
using hc::planning::GaitSettings;
using hc::planning::PlanSample;

namespace {

pinocchio::SE3 sole(double x, double y, double yaw = 0.0) {
  return pinocchio::SE3(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(), Eigen::Vector3d(x, y, 0.0));
}

GaitPlanner standing(GaitSettings s = {}) {
  GaitPlanner p(s);
  p.reset(0.0, sole(0.0, 0.12), sole(0.0, -0.12), Eigen::Vector3d(0.02, 0.0, 0.70));
  return p;
}

// Ideal feet: each swinging foot is exactly at its swing target; touchdown is detected once the target is
// at or below the ground (the last 3 mm of the swing), as the kinematic detector would.
struct IdealFeet {
  std::array<pinocchio::SE3, 2> sole;
  std::array<bool, 2> touch{{false, false}};
};
GaitEvents tick(GaitPlanner& p, double t, IdealFeet& f) {
  const PlanSample s = p.sample(t);
  for (int i = 0; i < 2; ++i) {
    f.sole[static_cast<std::size_t>(i)] = s.foot[static_cast<std::size_t>(i)].pose;
    f.touch[static_cast<std::size_t>(i)] = !s.foot[static_cast<std::size_t>(i)].stance &&
                                           s.foot[static_cast<std::size_t>(i)].pose.translation().z() <= 0.0;
  }
  return p.update(t, f.touch, f.sole);
}

}  // namespace

TEST(GaitPlanner, StandHoldsTheFootholdsAndTheCom) {
  GaitPlanner p = standing();
  IdealFeet f;
  for (double t = 0.0; t < 3.0; t += 0.002) tick(p, t, f);
  const PlanSample s = p.sample(3.0);
  EXPECT_TRUE(s.foot[0].stance && s.foot[1].stance);
  EXPECT_NEAR((s.com - Eigen::Vector3d(0.02, 0.0, 0.70)).norm(), 0.0, 1e-12);
  EXPECT_NEAR(s.foot[0].foothold.translation().y(), 0.12, 1e-12);
}

TEST(GaitPlanner, StepInPlaceScheduleAndSwingKinematics) {
  GaitSettings gs;
  GaitPlanner p = standing(gs);
  p.setMode(GaitMode::StepInPlace);
  IdealFeet f;
  tick(p, 0.0, f);
  // The first lift-off (left) is at t_start; nothing before.
  EXPECT_TRUE(p.sample(gs.t_start - 1e-3).foot[0].stance);
  const PlanSample mid = p.sample(gs.t_start + 0.5 * gs.t_swing);
  EXPECT_FALSE(mid.foot[0].stance);
  EXPECT_TRUE(mid.foot[1].stance);
  EXPECT_NEAR(mid.foot[0].phase, 0.5, 1e-9);
  // Apex: step height above the straight line lift-off -> foothold - depth.
  EXPECT_NEAR(mid.foot[0].pose.translation().z(), gs.step_height - 0.5 * gs.touchdown_depth, 1e-12);
  // Velocity and acceleration match central differences of the swing target.
  for (double ph : {0.1, 0.37, 0.5, 0.81}) {
    const double t = gs.t_start + ph * gs.t_swing, h = 1e-5;
    const PlanSample a = p.sample(t - h), b = p.sample(t), c = p.sample(t + h);
    const Eigen::Vector3d fd_v = (c.foot[0].pose.translation() - a.foot[0].pose.translation()) / (2 * h);
    const Eigen::Vector3d fd_a = (c.foot[0].pose.translation() - 2 * b.foot[0].pose.translation() + a.foot[0].pose.translation()) / (h * h);
    EXPECT_LE((fd_v - b.foot[0].vel).norm(), 1e-6) << ph;
    EXPECT_LE((fd_a - b.foot[0].acc).norm(), 1e-3) << ph;
  }
  // Heading rate of a turning swing (walking with wz): yaw rate and acceleration match differences.
  {
    GaitPlanner q = standing(gs);
    q.setMode(GaitMode::Walk);
    q.setVelocity(0.0, 0.0, 0.3);
    IdealFeet f2;
    tick(q, 0.0, f2);
    const double t = gs.t_start + 0.4 * gs.t_swing, h = 1e-5;
    auto yaw = [&](double tt) {
      const auto R = q.sample(tt).foot[0].pose.rotation();
      return std::atan2(R(1, 0), R(0, 0));
    };
    const PlanSample m = q.sample(t);
    ASSERT_FALSE(m.foot[0].stance);
    EXPECT_GT(std::abs(m.foot[0].yaw_rate), 0.1);
    EXPECT_NEAR((yaw(t + h) - yaw(t - h)) / (2 * h), m.foot[0].yaw_rate, 1e-6);
    EXPECT_NEAR((yaw(t + h) - 2 * yaw(t) + yaw(t - h)) / (h * h), m.foot[0].yaw_acc, 1e-3);
  }
  // Run with ideal feet: alternating steps, every touchdown accepted, footholds unchanged (in place).
  int liftoffs[2] = {0, 0}, touchdowns[2] = {0, 0};
  // (Ideal feet touch down at phase ~0.97 and every accepted touchdown starts double support at once, so the
  // clock gains a few ms per step: end the window well before the fifth lift-off.)
  for (double t = 0.0; t < gs.t_start + 4 * (gs.t_swing + gs.t_double) - 0.2; t += 0.002) {
    const GaitEvents e = tick(p, t, f);
    for (int i = 0; i < 2; ++i) {
      liftoffs[i] += e.liftoff[i];
      touchdowns[i] += e.touchdown[i];
    }
    EXPECT_FALSE(e.late_touchdown_timeout);
  }
  EXPECT_EQ(liftoffs[0], 2);
  EXPECT_EQ(liftoffs[1], 2);
  EXPECT_EQ(touchdowns[0], 2);
  EXPECT_EQ(touchdowns[1], 2);
  EXPECT_EQ(p.stepsCompleted(), 4);
  EXPECT_NEAR(p.foothold(0).translation().y(), 0.12, 1e-9);
  EXPECT_NEAR(p.foothold(1).translation().y(), -0.12, 1e-9);
}

TEST(GaitPlanner, EarlyTouchdownStartsDoubleSupportAndLateTouchdownHoldsTheClock) {
  GaitSettings gs;
  GaitPlanner p = standing(gs);
  p.setMode(GaitMode::StepInPlace);
  std::array<pinocchio::SE3, 2> soles{{sole(0.0, 0.12), sole(0.0, -0.12)}};
  p.update(0.0, {false, false}, soles);
  const double t_lift = gs.t_start;
  p.update(t_lift, {false, false}, soles);
  ASSERT_FALSE(p.stance(0));
  // Before the window a detection is ignored; after it, it is accepted and double support starts.
  p.update(t_lift + 0.5 * gs.t_swing, {true, false}, soles);
  EXPECT_FALSE(p.stance(0));
  const double t_early = t_lift + 0.8 * gs.t_swing;
  soles[0] = sole(0.003, 0.121, 0.01);
  const GaitEvents e = p.update(t_early, {true, false}, soles);
  EXPECT_TRUE(e.touchdown[0]);
  EXPECT_TRUE(p.stance(0));
  EXPECT_NEAR(p.foothold(0).translation().x(), 0.003, 1e-12);  // measured x, y, yaw; ground height
  EXPECT_NEAR(p.foothold(0).translation().z(), 0.0, 1e-12);
  // The right foot lifts t_double after the accepted touchdown, not after the scheduled one.
  EXPECT_TRUE(p.sample(t_early + gs.t_double - 1e-3).foot[1].stance);
  EXPECT_FALSE(p.sample(t_early + gs.t_double + 1e-3).foot[1].stance);
  // Late: no detection at the end of the right swing -> clock held, foot still swinging, timeout reported.
  const double t_lift_r = t_early + gs.t_double;
  p.update(t_lift_r, {false, false}, soles);
  ASSERT_FALSE(p.stance(1));
  bool timeout = false;
  double t_last = t_lift_r;
  for (double t = t_lift_r; t < t_lift_r + gs.t_swing + gs.max_late + 0.05; t += 0.002) {
    timeout = p.update(t, {false, false}, soles).late_touchdown_timeout || timeout;
    t_last = t;
  }
  EXPECT_TRUE(timeout);
  EXPECT_FALSE(p.stance(1));
  EXPECT_FALSE(p.sample(t_last).foot[1].stance);  // at the last update: still swinging at the end of the swing
  EXPECT_GT(p.sample(t_last).foot[1].phase, 0.999);
  EXPECT_TRUE(p.sample(t_last + 0.01).foot[1].stance);  // the plan expects the touchdown next
}

TEST(GaitPlanner, WalkingAdvancesTheFeetAtTheCommandedVelocity) {
  GaitSettings gs;
  gs.max_step = 0.3;
  GaitPlanner p = standing(gs);
  p.setMode(GaitMode::Walk);
  const double v = 0.05;
  p.setVelocity(v, 0.0, 0.0);
  IdealFeet f;
  const double T = gs.t_start + 6 * (gs.t_swing + gs.t_double);
  for (double t = 0.0; t < T; t += 0.002) tick(p, t, f);
  EXPECT_EQ(p.stepsCompleted(), 6);
  // First step a half stride (v cycle), then 2 v cycle per step; after 6 steps the trailing foot is at
  // 5 v cycle and the leading one at 6 v cycle (lateral spacing kept). The ideal feet touch down at phase
  // ~0.97, slightly short of the target, and the measured foothold is kept: tolerance 1 mm.
  const double c = gs.t_swing + gs.t_double;
  const double xl = p.foothold(0).translation().x(), xr = p.foothold(1).translation().x();
  EXPECT_NEAR(std::max(xl, xr), 6 * v * c, 1e-3);
  EXPECT_NEAR(std::min(xl, xr), 5 * v * c, 1e-3);
  EXPECT_NEAR(p.foothold(0).translation().y() - p.foothold(1).translation().y(), 0.24, 1e-3);
  // Stride clamp.
  GaitSettings g2;
  g2.max_step = 0.05;
  GaitPlanner q = standing(g2);
  q.setMode(GaitMode::Walk);
  q.setVelocity(1.0, 0.0, 0.0);
  IdealFeet f2;
  for (double t = 0.0; t < g2.t_start + g2.t_swing + 0.2; t += 0.002) tick(q, t, f2);
  EXPECT_NEAR(q.foothold(0).translation().x(), 0.05, 1e-3);
}

TEST(GaitPlanner, StopFinishesTheStepInProgress) {
  GaitSettings gs;
  GaitPlanner p = standing(gs);
  p.setMode(GaitMode::StepInPlace);
  IdealFeet f;
  double t = 0.0;
  for (; t < gs.t_start + 0.2; t += 0.002) tick(p, t, f);
  ASSERT_FALSE(p.stance(0));
  p.setMode(GaitMode::Stand);
  for (; t < gs.t_start + 5.0; t += 0.002) {
    const GaitEvents e = tick(p, t, f);
    EXPECT_FALSE(e.liftoff[1]);
  }
  EXPECT_EQ(p.stepsCompleted(), 1);
  EXPECT_EQ(p.mode(), GaitMode::Stand);
  EXPECT_TRUE(p.sample(t + 3.0).foot[1].stance);
}

TEST(GaitPlanner, SampleIsAPureFunctionOfTheState) {
  GaitSettings gs;
  gs.com_sway = 0.5;
  GaitPlanner p = standing(gs);
  p.setMode(GaitMode::Walk);
  p.setVelocity(0.05, 0.02, 0.1);
  IdealFeet f;
  for (double t = 0.0; t < 2.0; t += 0.002) tick(p, t, f);
  const PlanSample a = p.sample(2.3);
  for (int k = 0; k < 50; ++k) p.sample(2.0 + 0.02 * k);  // an MPC horizon's worth of queries
  const PlanSample b = p.sample(2.3);
  EXPECT_EQ((a.com - b.com).norm(), 0.0);
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(a.foot[static_cast<std::size_t>(i)].stance, b.foot[static_cast<std::size_t>(i)].stance);
    EXPECT_EQ((a.foot[static_cast<std::size_t>(i)].pose.toHomogeneousMatrix() - b.foot[static_cast<std::size_t>(i)].pose.toHomogeneousMatrix()).norm(), 0.0);
  }
}

// LIP CoM reference (D-033): c_ddot = omega^2 (c - zmp), velocity and acceleration consistent with the
// position (central differences), ZMP at the stance foot in single support, continuity across updates,
// bounded, and back over the feet after a stop.
TEST(GaitPlanner, LipReferenceIsAConsistentBoundedPendulumTrajectory) {
  GaitSettings gs;  // lip_reference = true
  GaitPlanner p = standing(gs);
  const double omega = std::sqrt(9.81 / 0.70);
  p.setMode(GaitMode::StepInPlace);
  IdealFeet f;
  double max_jump = 0.0, max_y = 0.0;
  Eigen::Vector3d c_prev = p.sample(0.0).com, v_prev = Eigen::Vector3d::Zero();
  const double T = gs.t_start + 4 * (gs.t_swing + gs.t_double);
  for (double t = 0.0; t < T; t += 0.002) {
    if (t > gs.t_start + 3.5 * (gs.t_swing + gs.t_double)) p.setMode(GaitMode::Stand);
    tick(p, t, f);
    const PlanSample s = p.sample(t);
    // Position continuity: a step no larger than the motion at the larger of the two velocities plus the
    // acceleration term (the velocity itself may change when an accepted touchdown changes the plan).
    max_jump = std::max(max_jump, (s.com - c_prev).norm() - std::max(s.com_vel.norm(), v_prev.norm()) * 0.002 -
                                      0.5 * s.com_acc.norm() * 0.002 * 0.002);
    c_prev = s.com;
    v_prev = s.com_vel;
    max_y = std::max(max_y, std::abs(s.com.y()));
    // LIP: c_ddot = omega^2 (c - zmp) horizontally.
    EXPECT_LE((s.com_acc.head<2>() - omega * omega * (s.com.head<2>() - s.zmp.head<2>())).norm(), 1e-9);
    // Single support: ZMP on the stance foot (+ the standing CoM offset 0.02 m ahead).
    for (int i = 0; i < 2; ++i)
      if (!s.foot[static_cast<std::size_t>(i)].stance) {
        const Eigen::Vector3d st = s.foot[static_cast<std::size_t>(1 - i)].foothold.translation();
        EXPECT_LE((s.zmp.head<2>() - st.head<2>() - Eigen::Vector2d(0.02, 0.0)).norm(), 1e-9) << t;
      }
  }
  EXPECT_LE(max_jump, 1e-6);      // continuous in time across updates and touchdowns
  EXPECT_LT(max_y, 0.12);         // the CoM stays between the feet (dynamic sway, not over the foot)
  EXPECT_GT(max_y, 0.02);         // but it does sway toward the stance foot
  // Derivatives of the sampled reference (between updates, on a fixed plan).
  for (double t0 : {T + 0.1, T + 0.5}) {
    const double h = 1e-4;
    const PlanSample a = p.sample(t0 - h), b = p.sample(t0), c = p.sample(t0 + h);
    EXPECT_LE(((c.com - a.com) / (2 * h) - b.com_vel).norm(), 1e-6);
    EXPECT_LE(((c.com_vel - a.com_vel) / (2 * h) - b.com_acc).norm(), 1e-5);
  }
  // Stopped: the reference returns over the feet midpoint (+ offset) and comes to rest.
  IdealFeet g;
  for (double t = T; t < T + 6.0; t += 0.002) tick(p, t, g);
  const PlanSample e = p.sample(T + 6.0);
  EXPECT_EQ(p.mode(), GaitMode::Stand);
  EXPECT_LE((e.com.head<2>() - Eigen::Vector2d(0.02, 0.0)).norm(), 2e-3);
  EXPECT_LE(e.com_vel.norm(), 1e-2);
}

// D-044: a recovery step requested while standing: one step of the requested foot to the requested foothold, lifting off
// after the delay, swinging for the requested duration; then standing again with the gait's swing duration.
TEST(GaitPlanner, RecoveryStepIsOneStepToTheRequestedFootholdThenStanding) {
  IdealFeet f;
  GaitPlanner q = standing();
  for (double t = 0.0; t < 0.5; t += 0.002) tick(q, t, f);
  ASSERT_TRUE(q.requestRecoveryStep(1, sole(0.15, -0.20), 0.05, 0.25));  // the right foot (index parity re-aligned)
  EXPECT_FALSE(q.requestRecoveryStep(0, sole(0.0, 0.3), 0.05, 0.25));   // one at a time
  double t_lift = -1.0, t_down = -1.0;
  for (double t = 0.5; t < 2.0; t += 0.002) {
    const GaitEvents ev = tick(q, t, f);
    if (ev.liftoff[1]) t_lift = t;
    if (ev.touchdown[1]) t_down = t;
    EXPECT_FALSE(ev.liftoff[0]);  // only the requested foot steps
  }
  EXPECT_NEAR(t_lift, 0.55, 0.005);
  EXPECT_NEAR(t_down - t_lift, 0.25, 0.01);
  // The landed foothold is the measured pose at the accepted touchdown (here the ideal foot just before its target).
  EXPECT_NEAR(q.foothold(1).translation().x(), 0.15, 1e-3);
  EXPECT_NEAR(q.foothold(1).translation().y(), -0.20, 1e-3);
  EXPECT_FALSE(q.recoveryStepActive());
  EXPECT_EQ(q.mode(), GaitMode::Stand);
  EXPECT_NEAR(q.settings().t_swing, GaitSettings{}.t_swing, 1e-12);  // the gait's swing duration restored
}

// Responsive footholds (D-063). The measured DCM follows the LIP with the stance ankle holding its CoP at the edge of its
// range against the error: e' = omega (e - h). An error it can remove before touchdown leaves the foothold alone (bitwise the
// plan without the option); a larger one moves the foothold until the NEW plan's DCM matches the measured one (the shift is
// larger than the error at touchdown, because the plan's ZMP reaches the new foot only during the double support). The shift
// is smooth, keeps the lateral distance to the stance foot, and is frozen late in the swing.
TEST(GaitPlanner, ResponsiveFootholdsTakeOnlyTheDcmErrorTheAnkleCannotRemove) {
  GaitSettings gs;
  gs.responsive_footholds = true;
  GaitSettings off = gs;
  off.responsive_footholds = false;
  struct Result {
    Eigen::Vector2d shift = Eigen::Vector2d::Zero(), error_td = Eigen::Vector2d::Zero(), left_td = Eigen::Vector2d::Zero();
    double max_jump = 0.0, late_change = 0.0;
  };
  auto run = [&](const Eigen::Vector2d& e0) {  // step in place; the error e0 appears at 30 % of the first (left) swing
    GaitPlanner p = standing(gs), ref = standing(off);
    p.setMode(GaitMode::StepInPlace);
    ref.setMode(GaitMode::StepInPlace);
    Result r;
    Eigen::Vector3d last = Eigen::Vector3d::Zero();
    Eigen::Vector2d at_lock = Eigen::Vector2d::Zero(), e = Eigen::Vector2d::Zero();
    const Eigen::Vector2d h(gs.foothold_cop_x, gs.foothold_cop_y);
    const std::array<bool, 2> no{{false, false}};
    const std::array<pinocchio::SE3, 2> soles{{sole(0.0, 0.12), sole(0.0, -0.12)}};
    bool pushed = false;
    const double w = ref.naturalFrequency(), dt = 0.002;
    for (int i = 0; i * dt < gs.t_start + 0.999 * gs.t_swing; ++i) {
      const double t = dt * i, phase = (t - gs.t_start) / gs.t_swing;
      ref.update(t, no, soles);
      if (phase >= 0.3 && !pushed) {
        e = e0;
        pushed = true;
      } else if (pushed) {  // the exact solution over one tick, per axis; the ankle stops at zero error
        for (int a = 0; a < 2; ++a) {
          const double sg = e(a) >= 0.0 ? 1.0 : -1.0, m = std::abs(e(a));
          e(a) = sg * std::max(0.0, h(a) + (m - h(a)) * std::exp(w * dt));
        }
      }
      const PlanSample s = ref.sample(t);
      const Eigen::Vector2d xi = s.com.head<2>() + s.com_vel.head<2>() / w + e;
      p.setMeasuredDcm(xi);
      p.update(t, no, soles);
      const PlanSample q = p.sample(t);
      if (!q.foot[0].stance) {
        if (phase > 0.02) r.max_jump = std::max(r.max_jump, (q.foot[0].pose.translation() - last).norm());
        last = q.foot[0].pose.translation();
        if (phase <= gs.foothold_lock_phase) at_lock = p.footholdShift();
        r.left_td = xi - (q.com.head<2>() + q.com_vel.head<2>() / w);
      }
    }
    r.shift = p.footholdShift();
    r.error_td = e;
    r.late_change = (r.shift - at_lock).norm();
    return r;
  };
  EXPECT_EQ(run(Eigen::Vector2d::Zero()).shift.norm(), 0.0);
  const double w = standing(gs).naturalFrequency(), T = 0.7 * gs.t_swing, reach = 1.0 - std::exp(-w * T);
  EXPECT_EQ(run({0.0, 0.95 * gs.foothold_cop_y * reach}).shift.norm(), 0.0);
  EXPECT_EQ(run({0.95 * gs.foothold_cop_x * reach, 0.0}).shift.norm(), 0.0);
  for (const Eigen::Vector2d& e0 : {Eigen::Vector2d(0.0, 0.020), Eigen::Vector2d(0.065, 0.0), Eigen::Vector2d(0.062, 0.018)}) {
    const Result r = run(e0);
    std::printf("  [responsive] DCM error (%.0f, %.0f) mm at 30 %% of the swing: without a step (%.0f, %.0f) mm at touchdown; foothold shift (%.0f, %.0f) mm, "
                "error left against the new plan (%.0f, %.0f) mm\n", 1e3 * e0.x(), 1e3 * e0.y(), 1e3 * r.error_td.x(), 1e3 * r.error_td.y(), 1e3 * r.shift.x(),
                1e3 * r.shift.y(), 1e3 * r.left_td.x(), 1e3 * r.left_td.y());
    for (int a = 0; a < 2; ++a) {
      if (e0(a) > 0.0) EXPECT_GT(r.shift(a), 0.0);
      else EXPECT_EQ(r.shift(a), 0.0);
    }
    EXPECT_GT(r.error_td.norm(), 0.015);
    EXPECT_LT(r.left_td.norm(), 0.5 * r.error_td.norm());
    EXPECT_LE(r.shift.norm(), gs.foothold_max_shift + 1e-9);
    EXPECT_LT(r.max_jump, 0.004);  // [m] per 2 ms tick, the swing motion included
    EXPECT_EQ(r.late_change, 0.0);
  }
  // Toward the stance foot: never closer than the minimum width (at most 0.24 - 0.14 = 0.10 m inward).
  const Result in = run({0.0, -0.05});
  EXPECT_LT(in.shift.y(), -0.02);
  EXPECT_GE(in.shift.y(), -(0.24 - gs.foothold_min_width) - 1e-9);
}
