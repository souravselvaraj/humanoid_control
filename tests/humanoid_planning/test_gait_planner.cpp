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
