// humanoid_mpc: the MPC <-> WBC wrench and momentum conventions against Pinocchio's dynamics, policy
// sampling and validity, and the runner on the standing problem.
#include "humanoid_mpc/centroidal_mpc.hpp"
#include "humanoid_mpc/policy.hpp"
#include "humanoid_planning/gait_planner.hpp"

#include <set>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <Eigen/Cholesky>
#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>

using namespace hc;
using Eigen::VectorXd;

namespace {

const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  return r;
}

}  // namespace

// The MPC input is (w_L, w_R) = [f; tau] in world axes about the sole reference points, and its momentum
// dynamics is  hdot_lin = m g + sum f,  hdot_ang = sum (p_i - c) x f_i + tau_i  (h = m hbar). The WBC applies
// lambda_i through J_i^T with J_i the LOCAL_WORLD_ALIGNED Jacobian of the same sole frames. With
// M a + b = S^T tau_j + sum J_i^T lambda_i and lambda_i = w_i, Pinocchio's hdot_G = A_G a + Adot_G v must equal the
// MPC formula for any q, v, tau_j: one convention on both sides.
TEST(MpcConventions, MpcWrenchesAndWbcLambdaGiveTheSameCentroidalDynamics) {
  const auto& m = robot().model();
  ASSERT_EQ(m.frames[robot().soleFrame(model::Side::Left)].name, "left_sole");   // the WBC contact frames
  ASSERT_EQ(m.frames[robot().soleFrame(model::Side::Right)].name, "right_sole");
  pinocchio::Data d(m);
  std::mt19937 rng(7);
  std::normal_distribution<double> n(0.0, 1.0);
  for (int trial = 0; trial < 20; ++trial) {
    VectorXd q = pinocchio::randomConfiguration(m, -VectorXd::Ones(m.nq) * 0.5, VectorXd::Ones(m.nq) * 0.5);
    q.head<3>() << n(rng), n(rng), 0.7;
    VectorXd v(m.nv), tau_j(23);
    for (int i = 0; i < m.nv; ++i) v(i) = n(rng);
    for (int i = 0; i < 23; ++i) tau_j(i) = 20 * n(rng);
    std::array<Eigen::Matrix<double, 6, 1>, 2> w;
    for (auto& wi : w)
      for (int r = 0; r < 6; ++r) wi(r) = (r < 3 ? 100.0 : 10.0) * n(rng);
    pinocchio::crba(m, d, q);
    d.M.triangularView<Eigen::StrictlyLower>() = d.M.transpose().triangularView<Eigen::StrictlyLower>();
    const VectorXd b = pinocchio::nonLinearEffects(m, d, q, v);
    pinocchio::computeJointJacobians(m, d, q);
    pinocchio::updateFramePlacements(m, d);
    VectorXd rhs = -b;
    rhs.tail(23) += tau_j;
    for (int i = 0; i < 2; ++i) {
      Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, m.nv);
      pinocchio::getFrameJacobian(m, d, robot().soleFrame(static_cast<model::Side>(i)), pinocchio::LOCAL_WORLD_ALIGNED, J);
      rhs += J.transpose() * w[static_cast<std::size_t>(i)];
    }
    const VectorXd a = d.M.ldlt().solve(rhs);
    pinocchio::computeCentroidalMomentumTimeVariation(m, d, q, v, a);
    const Eigen::Vector3d c = d.com[0];
    pinocchio::framesForwardKinematics(m, d, q);
    Eigen::Vector3d f_sum = robot().mass() * m.gravity.linear(), L_dot = Eigen::Vector3d::Zero();
    for (int i = 0; i < 2; ++i) {
      const Eigen::Vector3d p = d.oMf[robot().soleFrame(static_cast<model::Side>(i))].translation();
      f_sum += w[static_cast<std::size_t>(i)].head<3>();
      L_dot += (p - c).cross(w[static_cast<std::size_t>(i)].head<3>()) + w[static_cast<std::size_t>(i)].tail<3>();
    }
    EXPECT_LE((d.dhg.linear() - f_sum).norm(), 1e-9 * std::max(1.0, f_sum.norm())) << trial;
    EXPECT_LE((d.dhg.angular() - L_dot).norm(), 1e-9 * std::max(1.0, L_dot.norm())) << trial;
  }
}

TEST(MpcConventions, MeasuredStateIsMomentumOverMass) {
  const auto& m = robot().model();
  mpc::MpcSettings s;
  s.ocp.N = 2;
  mpc::CentroidalMpc mp(robot(), robot().standingConfiguration(), s);
  VectorXd q = robot().standingConfiguration(), v = VectorXd::Zero(m.nv), x;
  v(0) = 0.3;   // base forward (LOCAL)
  v(5) = 0.2;   // base yaw rate
  v(10) = 1.0;  // a joint
  mp.measuredState(q, v, x);
  pinocchio::Data d(m);
  pinocchio::computeCentroidalMomentum(m, d, q, v);
  EXPECT_LE((x.head<3>() * robot().mass() - d.hg.linear()).norm(), 1e-12);
  EXPECT_LE((x.segment<3>(3) * robot().mass() - d.hg.angular()).norm(), 1e-12);
  EXPECT_EQ((x.tail(m.nq) - q).norm(), 0.0);
  // The linear part is the CoM velocity.
  pinocchio::centerOfMass(m, d, q, v);
  EXPECT_LE((x.head<3>() - d.vcom[0]).norm(), 1e-12);
}

TEST(MpcPolicy, SamplingInterpolatesOnTheManifoldHoldsInputsAndRefusesOutsideValidity) {
  const auto& m = robot().model();
  mpc::MpcPolicy p;
  p.allocate(3, 36, 35);
  p.t0 = 1.0;
  p.dt = 0.02;
  p.valid_until = 1.05;
  p.valid = true;
  VectorXd q0 = robot().standingConfiguration();
  VectorXd dq = VectorXd::Zero(m.nv);
  dq(0) = 0.1;
  dq(5) = 0.5;  // yaw rate
  dq(9) = 0.3;
  for (int k = 0; k <= 3; ++k) {
    VectorXd qk(m.nq);
    pinocchio::integrate(m, q0, dq * (k * p.dt), qk);
    p.xs[static_cast<std::size_t>(k)].tail(m.nq) = qk;
    p.xs[static_cast<std::size_t>(k)].head<6>().setConstant(0.01 * k);
  }
  for (int k = 0; k < 3; ++k) {
    p.us[static_cast<std::size_t>(k)].setZero();
    p.us[static_cast<std::size_t>(k)](2) = 100.0 + k;  // left f_z
    p.us[static_cast<std::size_t>(k)](8) = 200.0 + k;  // right f_z
  }
  mpc::PolicySampler sampler(robot());
  mpc::PolicySample s;
  sampler.allocate(s);
  EXPECT_FALSE(sampler.sample(p, 0.99, s));
  EXPECT_FALSE(sampler.sample(p, 1.051, s));
  ASSERT_TRUE(sampler.sample(p, 1.0, s));
  EXPECT_LE((s.q - p.xs[0].tail(m.nq)).norm(), 1e-12);
  ASSERT_TRUE(sampler.sample(p, 1.03, s));  // stage 1, alpha 0.5
  EXPECT_EQ(s.stage, 1);
  EXPECT_NEAR(s.alpha, 0.5, 1e-9);
  VectorXd q_mid(m.nq);
  pinocchio::integrate(m, q0, dq * 0.03, q_mid);  // constant velocity: the geodesic midpoint
  EXPECT_LE((s.q - q_mid).norm(), 1e-9);
  EXPECT_LE((s.v - dq).norm(), 1e-9);
  EXPECT_NEAR(s.hbar(0), 0.015, 1e-12);
  EXPECT_EQ(s.wrench[0](2), 101.0);  // zero-order hold of stage 1
  EXPECT_NEAR(s.com_acc.z(), -9.81 + (101.0 + 201.0) / robot().mass(), 1e-12);
  // Linear interpolation between stage midpoints (D-062): the held value at a midpoint, the mean at a stage boundary
  // (continuous there), held where the contact mode changes and before the first midpoint.
  sampler.interpolate_inputs = true;
  auto fz = [&](double t) {
    EXPECT_TRUE(sampler.sample(p, t, s));
    EXPECT_LE((s.v - dq).norm(), 1e-9);  // constant velocity: unchanged
    return s.wrench[0](2);
  };
  EXPECT_NEAR(fz(1.03), 101.0, 1e-9);
  EXPECT_NEAR(fz(1.035), 101.25, 1e-9);
  EXPECT_NEAR(s.com_acc.z(), -9.81 + (101.25 + 201.25) / robot().mass(), 1e-9);
  EXPECT_NEAR(fz(1.04 - 1e-7), fz(1.04 + 1e-7), 1e-4);
  EXPECT_NEAR(fz(1.04), 101.5, 1e-6);
  EXPECT_NEAR(fz(1.005), 100.0, 1e-9);
  p.stance[2] = {true, false};
  EXPECT_NEAR(fz(1.04 - 1e-7), 101.0, 1e-6);
  EXPECT_NEAR(fz(1.04 + 1e-7), 102.0, 1e-6);
  p.valid = false;
  EXPECT_FALSE(sampler.sample(p, 1.02, s));
}

TEST(CentroidalMpc, StandingPlansArePublishedAndCarryTheWeight) {
  const auto& m = robot().model();
  const VectorXd q = robot().standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  const Eigen::Vector3d c = pinocchio::centerOfMass(m, d, q);
  planning::GaitPlanner plan;
  plan.reset(0.0, d.oMf[robot().soleFrame(model::Side::Left)], d.oMf[robot().soleFrame(model::Side::Right)], c);
  mpc::MpcSettings s;
  mpc::CentroidalMpc mp(robot(), q, s);
  mpc::MpcPolicy pol = mp.makePolicy();
  const VectorXd v = VectorXd::Zero(m.nv);
  const mpc::MpcTickInfo i0 = mp.initialize(0.0, q, v, plan, pol);
  ASSERT_TRUE(i0.published) << i0.reason;
  for (int tick = 1; tick <= 10; ++tick) {
    const mpc::MpcTickInfo it = mp.update(0.02 * tick, q, v, plan, pol);
    ASSERT_TRUE(it.published) << it.reason << " at tick " << tick;
  }
  EXPECT_EQ(pol.seq, 11u);
  const double fz = pol.us[0](2) + pol.us[0](8);
  EXPECT_NEAR(fz, robot().mass() * 9.81, 0.01 * robot().mass() * 9.81);
  EXPECT_LE(pol.xs[5].head<3>().norm(), 1e-3);  // standing: no momentum planned
}

// Review finding 2 (D-041): deliberately invalid plans are rejected by the gate (independently of the solver's
// status), with the expected criterion, and the next tick publishes again.
TEST(CentroidalMpc, TheGateRejectsDeliberatelyInvalidPlans) {
  const auto& m = robot().model();
  const VectorXd q = robot().standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  const Eigen::Vector3d c = pinocchio::centerOfMass(m, d, q);
  planning::GaitPlanner plan;
  plan.reset(0.0, d.oMf[robot().soleFrame(model::Side::Left)], d.oMf[robot().soleFrame(model::Side::Right)], c);
  mpc::MpcSettings s;  // the physical gate thresholds are GateSettings' defaults (D-041)
  mpc::CentroidalMpc mp(robot(), q, s);
  mpc::MpcPolicy pol = mp.makePolicy();
  const VectorXd v = VectorXd::Zero(m.nv);
  ASSERT_TRUE(mp.initialize(0.0, q, v, plan, pol).published);
  EXPECT_EQ(mp.settings().gate.stages, 6);  // floor(0.1 / 0.02) + 1: every stage the WBC can sample
  double t = 0.0;
  const struct {
    mpc::PlanFault fault;
    const char* reason;
  } cases[] = {{mpc::PlanFault::NonFinite, "non_finite"},
               {mpc::PlanFault::InitialState, "initial_state"},
               {mpc::PlanFault::Defect, "defect"},
               {mpc::PlanFault::LateFriction, "defect"},  // the extra force also breaks stage 5's momentum dynamics (checked first)
               {mpc::PlanFault::SolverFailure, "solver"}};
  for (const auto& cs : cases) {
    for (int k = 0; k < 3; ++k) ASSERT_TRUE(mp.update(t += 0.02, q, v, plan, pol).published);
    const std::uint64_t seq = pol.seq;
    mp.injectPlanFault(cs.fault);
    const mpc::MpcTickInfo bad = mp.update(t += 0.02, q, v, plan, pol);
    EXPECT_FALSE(bad.published) << cs.reason;
    EXPECT_STREQ(bad.reason, cs.reason);
    EXPECT_EQ(pol.seq, seq);  // nothing was published
    EXPECT_GT(bad.gate.gate_us, 0.0);  // the gate ran whatever the solver's status
    if (cs.fault == mpc::PlanFault::SolverFailure) {
      EXPECT_TRUE(bad.gate.pass);  // a sound plan; the status alone rejects it
    }
    if (cs.fault == mpc::PlanFault::Defect) {
      EXPECT_GT(bad.gate.defect_pos, 4e-3);
      EXPECT_TRUE(bad.gate.defect_group_stage[2] == 2 || bad.gate.defect_group_stage[2] == 3);
    }
    if (cs.fault == mpc::PlanFault::LateFriction) {
      EXPECT_GT(bad.gate.friction_use, 1.5);  // stage 5: beyond the old 3-stage gate, inside the policy's validity
      EXPECT_EQ(bad.gate.stages_judged, 6);
    }
    const mpc::MpcTickInfo next = mp.update(t += 0.02, q, v, plan, pol);
    EXPECT_TRUE(next.published) << cs.reason << ": " << next.reason;
    // Unusable iterates are re-seeded; a plan rejected on a physical criterion is the next tick's warm start.
    const bool unusable = cs.fault == mpc::PlanFault::NonFinite || cs.fault == mpc::PlanFault::InitialState ||
                          cs.fault == mpc::PlanFault::SolverFailure;
    EXPECT_EQ(next.reseeded, unusable) << cs.reason;
    if (!unusable) {
      EXPECT_EQ(next.shifted, 1);
    }
    std::printf("  [gate] %-14s rejected as \"%s\" (gate %.0f us); next tick published (%s)\n", cs.reason, bad.reason, bad.gate.gate_us,
                next.reseeded ? "re-seeded" : "warm, shifted 1 stage");
  }
}

// Review finding 5 (D-041): after a gap of several MPC periods between solves (skipped requests, a stalled worker)
// the warm start must be shifted by the elapsed time. Stepping plan with a lift-off inside the horizon; between
// solves the "measurement" is the published policy itself (perfect tracking), so only the warm start differs.
// The pre-review one-stage shift misaligns the guess by gap - 1 stages (contact modes and states two stages off).
TEST(CentroidalMpc, WarmStartIsShiftedByTheElapsedTimeBetweenSolves) {
  const auto& m = robot().model();
  const VectorXd q = robot().standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  const Eigen::Vector3d c = pinocchio::centerOfMass(m, d, q);
  struct Outcome {
    int shifted = -1;
    bool published = false;
    double defect_hang = 0.0, defect_pos = 0.0, defect_ori = 0.0, stationarity = 0.0;
  };
  auto run = [&](bool by_elapsed, int gap) {
    planning::GaitSettings gs;
    gs.t_start = 0.9;  // lift-off 0.1 s after the first solve: inside the 0.5 s horizon
    planning::GaitPlanner plan(gs);
    const std::array<pinocchio::SE3, 2> soles{{d.oMf[robot().soleFrame(model::Side::Left)], d.oMf[robot().soleFrame(model::Side::Right)]}};
    plan.reset(0.0, soles[0], soles[1], c);
    plan.setMode(planning::GaitMode::StepInPlace);
    mpc::MpcSettings s;
    s.shift_by_elapsed_time = by_elapsed;
    mpc::CentroidalMpc mp(robot(), q, s);
    mpc::MpcPolicy pol = mp.makePolicy();
    mpc::PolicySampler sampler(robot());
    mpc::PolicySample smp;
    sampler.allocate(smp);
    double t = 0.8;
    plan.update(t, {false, false}, soles);
    EXPECT_TRUE(mp.initialize(t, q, VectorXd::Zero(m.nv), plan, pol).published);
    for (int k = 0; k < 3; ++k) {  // warm up on the 1-period schedule
      t += 0.02;
      plan.update(t, {false, false}, soles);
      EXPECT_TRUE(sampler.sample(pol, t, smp));
      EXPECT_TRUE(mp.update(t, smp.q, smp.v, plan, pol).published);
    }
    t += 0.02 * gap;  // the requests in between were skipped
    plan.update(t, {false, false}, soles);
    EXPECT_TRUE(sampler.sample(pol, t, smp));  // gap <= validity: the policy still covers t
    const mpc::MpcTickInfo info = mp.update(t, smp.q, smp.v, plan, pol);
    Outcome o;
    o.shifted = info.shifted;
    o.published = info.published;
    o.defect_hang = info.gate.defect_hang;
    o.defect_pos = info.gate.defect_pos;
    o.defect_ori = info.gate.defect_ori;
    o.stationarity = info.stationarity;
    return o;
  };
  for (int gap : {3, 4}) {
    const Outcome a = run(true, gap), b = run(false, gap);
    std::printf("  [warm start] gap %d periods: elapsed-time shift %d stages: published %d, defects hang %.1e pos %.1e ori %.1e, "
                "stationarity %.1e | one-stage shift: published %d, defects hang %.1e pos %.1e ori %.1e, stationarity %.1e\n",
                gap, a.shifted, a.published, a.defect_hang, a.defect_pos, a.defect_ori, a.stationarity, b.published, b.defect_hang,
                b.defect_pos, b.defect_ori, b.stationarity);
    EXPECT_EQ(a.shifted, gap);
    EXPECT_EQ(b.shifted, 1);
    EXPECT_TRUE(a.published);
    // The aligned warm start is (much) closer to consistent after one iteration.
    EXPECT_LT(std::max({a.defect_hang / 1e-3, a.defect_pos / 5e-4, a.defect_ori / 1e-3}),
              std::max({b.defect_hang / 1e-3, b.defect_pos / 5e-4, b.defect_ori / 1e-3}));
  }
}

// Adaptive RTI (D-052): RTI-1 stays the baseline; with adaptive_iterations > 0 extra iterations are taken when the contact
// modes of the first stages change against the warm start (an accepted early or late touchdown makes the planner's clock
// jump; a planned lift-off does not: the warm start is shifted with its modes) or the gate rejects on a criterion that
// iterating reduces, and only within the time budget; budget 0 refuses them. The gate's thresholds are unchanged.
TEST(CentroidalMpc, AdaptiveRtiAddsBoundedIterationsAtContactTransitionsWithinItsBudget) {
  const auto& m = robot().model();
  const VectorXd q = robot().standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  const Eigen::Vector3d c = pinocchio::centerOfMass(m, d, q);
  struct Run {
    int extra = 0, transition_ticks = 0, refused = 0;
    double worst_defect_ratio = 0.0;  // largest max(defect / threshold) over the ticks around the lift-off
  };
  auto run = [&](int adaptive, double budget_us) {
    planning::GaitSettings gs;
    gs.t_start = 0.9;
    planning::GaitPlanner plan(gs);
    const std::array<pinocchio::SE3, 2> soles{{d.oMf[robot().soleFrame(model::Side::Left)], d.oMf[robot().soleFrame(model::Side::Right)]}};
    plan.reset(0.0, soles[0], soles[1], c);
    plan.setMode(planning::GaitMode::StepInPlace);
    mpc::MpcSettings s;
    s.adaptive_iterations = adaptive;
    s.adaptive_deadline_us = budget_us;
    s.adaptive_margin_us = 0.0;
    mpc::CentroidalMpc mp(robot(), q, s);
    mpc::MpcPolicy pol = mp.makePolicy();
    mpc::PolicySampler sampler(robot());
    mpc::PolicySample smp;
    sampler.allocate(smp);
    double t = 0.8;
    plan.update(t, {false, false}, soles);
    EXPECT_TRUE(mp.initialize(t, q, VectorXd::Zero(m.nv), plan, pol).published);
    Run r;
    for (int k = 0; k < 55; ++k) {  // lift-off at 1.40 s; an EARLY touchdown accepted at 1.76 s (phase 0.72 of the 0.5 s
                                    // swing): the planner's clock jumps and the first stages' contact modes change
      t += 0.02;
      const bool touch = t >= 1.76 - 1e-9;
      plan.update(t, {touch, touch}, soles);
      EXPECT_TRUE(sampler.sample(pol, t, smp));
      const mpc::MpcTickInfo info = mp.update(t, smp.q, smp.v, plan, pol);
      if (std::getenv("HC_DEBUG_ADAPTIVE"))
        std::printf("    t %.2f stance %d%d published %d reason %s reseeded %d shifted %d extra %d refused %d\n", t, plan.stance(0), plan.stance(1),
                    info.published, info.reason, info.reseeded, info.shifted, info.extra_iterations, info.budget_refused);
      r.extra += info.extra_iterations;
      if (info.extra_iterations > 0 && std::string(info.extra_trigger) == "transition") ++r.transition_ticks;
      if (info.budget_refused) ++r.refused;
      EXPECT_LE(info.extra_iterations, adaptive);
      r.worst_defect_ratio = std::max({r.worst_defect_ratio, info.gate.defect_hang / 1e-3, info.gate.defect_pos / 5e-4, info.gate.defect_ori / 1e-3});
    }
    return r;
  };
  const Run base = run(0, 1e9), ample = run(2, 1e9), none = run(2, 0.0);
  std::printf("  [adaptive RTI] RTI-1: extra %d, worst defect/threshold %.2f | adaptive, ample budget: extra %d (transition ticks %d), worst %.2f | "
              "adaptive, budget 0: extra %d, refused %d\n",
              base.extra, base.worst_defect_ratio, ample.extra, ample.transition_ticks, ample.worst_defect_ratio, none.extra, none.refused);
  EXPECT_EQ(base.extra, 0);
  EXPECT_GE(ample.transition_ticks, 1);
  EXPECT_LE(ample.worst_defect_ratio, base.worst_defect_ratio);
  EXPECT_EQ(none.extra, 0);
  EXPECT_GE(none.refused, 1);
}

// D-053: stage-parallel evaluation and the removed redundant SQP work must not change any number.
namespace {
struct TickRecord {
  bool published = false;
  std::string reason;
  std::vector<VectorXd> xs, us;
  double defect_pos = 0.0, stance_res = 0.0;
};
// Step in place through a lift-off and an EARLY touchdown (planner clock jump: contact modes of the first stages change),
// with RTI `iterations` per tick and a pool of `threads`.
std::vector<TickRecord> stepInPlaceRun(int threads, int iterations, bool warm = false, int* qp_iterations = nullptr, int* cold_retries = nullptr) {
  const auto& m = robot().model();
  const VectorXd q = robot().standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  const Eigen::Vector3d c = pinocchio::centerOfMass(m, d, q);
  planning::GaitSettings gs;
  gs.t_start = 0.9;
  planning::GaitPlanner plan(gs);
  const std::array<pinocchio::SE3, 2> soles{{d.oMf[robot().soleFrame(model::Side::Left)], d.oMf[robot().soleFrame(model::Side::Right)]}};
  plan.reset(0.0, soles[0], soles[1], c);
  plan.setMode(planning::GaitMode::StepInPlace);
  mpc::MpcSettings s;
  s.iterations = iterations;
  s.threads = threads;
  s.qp_warm_start = warm;
  mpc::CentroidalMpc mp(robot(), q, s);
  mpc::MpcPolicy pol = mp.makePolicy();
  mpc::PolicySampler sampler(robot());
  mpc::PolicySample smp;
  sampler.allocate(smp);
  double t = 0.8;
  plan.update(t, {false, false}, soles);
  std::vector<TickRecord> out;
  mp.initialize(t, q, VectorXd::Zero(m.nv), plan, pol);
  for (int k = 0; k < 55; ++k) {
    t += 0.02;
    const bool touch = t >= 1.76 - 1e-9;
    plan.update(t, {touch, touch}, soles);
    if (!sampler.sample(pol, t, smp)) break;
    const mpc::MpcTickInfo info = mp.update(t, smp.q, smp.v, plan, pol);
    TickRecord r;
    r.published = info.published;
    r.reason = info.reason;
    r.xs = mp.plannedStates();
    r.us = mp.plannedInputs();
    r.defect_pos = info.gate.defect_pos;
    r.stance_res = info.gate.stance_res_lin;
    if (qp_iterations != nullptr) *qp_iterations += info.phases.qp_iterations;
    if (cold_retries != nullptr) *cold_retries += info.phases.qp_cold_retries;
    out.push_back(std::move(r));
  }
  return out;
}
}  // namespace

// The persistent pool's regions (stage evaluation, linearization, equality projection and recovery, KKT check, gate
// evaluations) give plans and gate verdicts EXACTLY equal (==, not a tolerance) to the serial loops, tick after tick,
// for RTI-1 and RTI-2: stages write only their own storage and every reduction runs in stage order.
TEST(ParallelMpc, StageParallelPlansAreBitwiseEqualToSerial) {
  for (int iterations : {1, 2}) {
    const auto serial = stepInPlaceRun(1, iterations);
    ASSERT_GE(serial.size(), 50u);
    for (int threads : {2, 4}) {
      const auto par = stepInPlaceRun(threads, iterations);
      ASSERT_EQ(par.size(), serial.size());
      for (std::size_t i = 0; i < serial.size(); ++i) {
        ASSERT_EQ(par[i].published, serial[i].published) << "tick " << i;
        ASSERT_EQ(par[i].reason, serial[i].reason) << "tick " << i;
        ASSERT_EQ(par[i].defect_pos, serial[i].defect_pos) << "tick " << i;
        ASSERT_EQ(par[i].stance_res, serial[i].stance_res) << "tick " << i;
        for (std::size_t k = 0; k < serial[i].xs.size(); ++k) ASSERT_TRUE(par[i].xs[k] == serial[i].xs[k]) << "tick " << i << " stage " << k;
        for (std::size_t k = 0; k < serial[i].us.size(); ++k) ASSERT_TRUE(par[i].us[k] == serial[i].us[k]) << "tick " << i << " stage " << k;
      }
    }
  }
}

// D-059: with the central-path QP warm start the plans are the cold start's to the QP tolerance (same gate verdicts),
// through a lift-off and an early touchdown, with fewer interior-point iterations and no cold re-solve; serial and pooled
// runs stay bitwise equal.
TEST(ParallelMpc, WarmStartedQpsGiveTheSamePlansWithFewerIterations) {
  for (int iterations : {1, 2}) {
    int it_cold = 0, it_warm = 0, retries = 0;
    const auto cold = stepInPlaceRun(1, iterations, false, &it_cold);
    const auto warm = stepInPlaceRun(1, iterations, true, &it_warm, &retries);
    const auto pooled = stepInPlaceRun(3, iterations, true);
    ASSERT_EQ(cold.size(), warm.size());
    ASSERT_EQ(pooled.size(), warm.size());
    double dx = 0.0;
    for (std::size_t i = 0; i < cold.size(); ++i) {
      EXPECT_EQ(warm[i].published, cold[i].published) << "tick " << i;
      for (std::size_t k = 0; k < cold[i].xs.size(); ++k) {
        dx = std::max(dx, (warm[i].xs[k] - cold[i].xs[k]).lpNorm<Eigen::Infinity>());
        ASSERT_TRUE(pooled[i].xs[k] == warm[i].xs[k]) << "tick " << i << " stage " << k;
      }
    }
    std::printf("  [warm QP] RTI-%d: %zu ticks, interior-point iterations %d cold, %d warm, %d cold re-solves; max |dx| %.1e\n", iterations, cold.size(),
                it_cold, it_warm, retries, dx);
    EXPECT_LT(it_warm, 0.9 * it_cold);
    EXPECT_EQ(retries, 0);
    EXPECT_LT(dx, 1e-4);
  }
}

// Full-step SQP without the final linearization (D-053): the iterate is unchanged by it, and resuming (calling solve()
// again on the returned trajectory) evaluates exactly the skipped linearization: two 1-iteration solves equal one
// 2-iteration solve, bitwise, serial or on a pool.
TEST(ParallelMpc, ResumedSolveEqualsOneLongerSolve) {
  const auto& m = robot().model();
  const VectorXd q = robot().standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  mpc::CentroidalOcp ocp(robot(), mpc::CentroidalSettings{});
  ocp.setAnchor(model::Side::Left, d.oMf[robot().soleFrame(model::Side::Left)]);
  ocp.setAnchor(model::Side::Right, d.oMf[robot().soleFrame(model::Side::Right)]);
  const VectorXd x_ref = mpc::CentroidalOcp::stateFromConfiguration(q);
  ocp.setStateReference(x_ref);
  ocp.setInputReference(ocp.gravityCompensation(x_ref));
  VectorXd x0 = x_ref;
  x0(0) = 0.15;  // CoM velocity 0.15 m/s (a push)
  x0(7) += 0.01;  // base y offset 1 cm
  const int N = ocp.horizon();
  auto solveWith = [&](std::vector<int> chunks, bool final_lin, int threads) {
    std::vector<VectorXd> xs(static_cast<std::size_t>(N + 1), x0), us(static_cast<std::size_t>(N), ocp.inputReference(0));
    ocp::SqpSolver solver(ocp, qp::HpipmMode::Balance, 10, 100, ocp::QpStrategy::ProjectEqualities);
    std::unique_ptr<common::WorkerPool> pool;
    if (threads > 1) {
      pool = std::make_unique<common::WorkerPool>(threads);
      solver.setWorkerPool(pool.get());
    }
    for (std::size_t c = 0; c < chunks.size(); ++c) {
      ocp::SqpSettings ss;
      ss.max_iterations = chunks[c];
      ss.line_search = false;
      ss.final_linearization = final_lin;
      const ocp::SqpResult r = solver.solve(x0, xs, us, ss);
      EXPECT_TRUE(r.status == ocp::SqpStatus::IterationLimit || r.status == ocp::SqpStatus::Converged) << ocp::toString(r.status);
      EXPECT_EQ(r.residuals_valid, final_lin);
    }
    return std::make_pair(xs, us);
  };
  const auto two = solveWith({2}, true, 1);
  for (const auto& other : {solveWith({2}, false, 1), solveWith({1, 1}, false, 1), solveWith({1, 1}, false, 4), solveWith({2}, true, 4)}) {
    for (int k = 0; k <= N; ++k) ASSERT_TRUE(other.first[static_cast<std::size_t>(k)] == two.first[static_cast<std::size_t>(k)]) << "stage " << k;
    for (int k = 0; k < N; ++k) ASSERT_TRUE(other.second[static_cast<std::size_t>(k)] == two.second[static_cast<std::size_t>(k)]) << "stage " << k;
  }
}

// D-053: the arrival class of an MPC output is a pure function of the controller times (no threads needed to test it).
TEST(PolicyArrival, ClassifiedFromTheTimesAlone) {
  using mpc::classifyArrival;
  using mpc::PolicyArrival;
  EXPECT_EQ(classifyArrival(false, 1.0, 1.0, 0.02, 0.01), PolicyArrival::Rejected);
  EXPECT_EQ(classifyArrival(true, 1.0, 1.004, 0.02, 0.01), PolicyArrival::OnTime);
  EXPECT_EQ(classifyArrival(true, 1.0, 1.02, 0.02, 0.01), PolicyArrival::OnTime);  // exactly due
  EXPECT_EQ(classifyArrival(true, 1.0, 1.022, 0.02, 0.01), PolicyArrival::Late);
  EXPECT_EQ(classifyArrival(true, 1.0, 1.03, 0.02, 0.01), PolicyArrival::Late);  // at the bound
  EXPECT_EQ(classifyArrival(true, 1.0, 1.032, 0.02, 0.01), PolicyArrival::Expired);
  EXPECT_EQ(classifyArrival(true, 1.0, 1.022, 0.02, 0.0), PolicyArrival::Expired);  // no lateness allowed
  EXPECT_EQ(classifyArrival(false, 1.0, 1.5, 0.02, 0.01), PolicyArrival::Rejected);
}

namespace {
struct AdaptiveTick {
  bool published = false, restored = false, refused = false;
  int extra = 0;
  std::vector<VectorXd> xs, us;
};
// Step in place through a lift-off and an early touchdown with adaptive RTI. request_age_ns: the request stamp handed to
// update() lies this far in the past (0: the entry of update()); fail_extra: every extra iteration is reported failed.
std::vector<AdaptiveTick> adaptiveRun(int adaptive, double deadline_us, std::int64_t request_age_ns, bool fail_extra) {
  const auto& m = robot().model();
  const VectorXd q = robot().standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  const Eigen::Vector3d c = pinocchio::centerOfMass(m, d, q);
  planning::GaitSettings gs;
  gs.t_start = 0.9;
  planning::GaitPlanner plan(gs);
  const std::array<pinocchio::SE3, 2> soles{{d.oMf[robot().soleFrame(model::Side::Left)], d.oMf[robot().soleFrame(model::Side::Right)]}};
  plan.reset(0.0, soles[0], soles[1], c);
  plan.setMode(planning::GaitMode::StepInPlace);
  mpc::MpcSettings s;
  s.adaptive_iterations = adaptive;
  s.adaptive_deadline_us = deadline_us;
  s.adaptive_margin_us = 0.0;
  mpc::CentroidalMpc mp(robot(), q, s);
  mpc::MpcPolicy pol = mp.makePolicy();
  mpc::PolicySampler sampler(robot());
  mpc::PolicySample smp;
  sampler.allocate(smp);
  double t = 0.8;
  plan.update(t, {false, false}, soles);
  mp.initialize(t, q, VectorXd::Zero(m.nv), plan, pol);
  if (fail_extra) mp.injectPlanFault(mpc::PlanFault::ExtraIterationFailure, 1000);
  std::vector<AdaptiveTick> out;
  for (int k = 0; k < 55; ++k) {
    t += 0.02;
    const bool touch = t >= 1.76 - 1e-9;
    plan.update(t, {touch, touch}, soles);
    if (!sampler.sample(pol, t, smp)) break;
    const std::int64_t req = request_age_ns > 0 ? mpc::monotonicNs() - request_age_ns : 0;
    const mpc::MpcTickInfo info = mp.update(t, smp.q, smp.v, plan, pol, req);
    AdaptiveTick r;
    r.published = info.published;
    r.restored = info.candidate_restored;
    r.refused = info.budget_refused;
    r.extra = info.extra_iterations;
    r.xs = mp.plannedStates();
    r.us = mp.plannedInputs();
    out.push_back(std::move(r));
  }
  return out;
}
bool samePlan(const AdaptiveTick& a, const AdaptiveTick& b) {
  for (std::size_t k = 0; k < a.xs.size(); ++k)
    if (!(a.xs[k] == b.xs[k])) return false;
  for (std::size_t k = 0; k < a.us.size(); ++k)
    if (!(a.us[k] == b.us[k])) return false;
  return a.published == b.published;
}
}  // namespace

// The adaptive deadline counts from the REQUEST stamp (D-053): a request that is already older than the deadline gets
// no extra iteration (refusals counted) and behaves exactly as RTI-1, bitwise.
TEST(CentroidalMpc, AdaptiveDeadlineCountsFromTheRequest) {
  const auto rti1 = adaptiveRun(0, 1e9, 0, false);
  const auto exhausted = adaptiveRun(2, 20000.0, static_cast<std::int64_t>(30e6), false);  // request 30 ms old
  const auto ample = adaptiveRun(2, 1e9, 0, false);
  ASSERT_EQ(exhausted.size(), rti1.size());
  int refused = 0, extra_ample = 0;
  for (std::size_t i = 0; i < rti1.size(); ++i) {
    EXPECT_EQ(exhausted[i].extra, 0);
    refused += exhausted[i].refused;
    EXPECT_TRUE(samePlan(exhausted[i], rti1[i])) << "tick " << i;
  }
  for (const auto& a : ample) extra_ample += a.extra;
  EXPECT_GE(refused, 1);
  EXPECT_GE(extra_ample, 1);
}

// A plan the gate certified before an extra iteration is kept (D-053): when the extra iteration fails (injected QP
// failure), that plan is published, bitwise equal to the RTI-1 plan of the same request.
TEST(CentroidalMpc, AdaptiveKeepsTheCertifiedCandidateWhenAnExtraIterationFails) {
  const auto rti1 = adaptiveRun(0, 1e9, 0, false);
  const auto failing = adaptiveRun(2, 1e9, 0, true);
  int restored = 0;
  for (std::size_t i = 0; i < std::min(rti1.size(), failing.size()); ++i) {
    if (!samePlan(failing[i], rti1[i])) {
      // Only a gate-triggered extra (no certified candidate) may make the runs diverge; it is then rejected.
      EXPECT_FALSE(failing[i].published) << "tick " << i;
      break;
    }
    if (failing[i].restored) {
      ++restored;
      EXPECT_TRUE(failing[i].published);
    }
  }
  std::printf("  [adaptive candidate] restored %d\n", restored);
  EXPECT_GE(restored, 1);
}

// D-071: a contact change exactly on a stage midpoint (the 2 ms tick grid meets the midpoints every 20 ms) is assigned to the same
// absolute stage by every plan, whatever round-off its time and the plans' start times carry. The rule without the offset
// (plain midpoint) is shown to fail on the same numbers, so this test can tell the two apart.
TEST(CentroidalMpc, AContactChangeOnAStageMidpointBelongsToTheSameStageInEveryPlan) {
  const double dt = 0.02;
  const int N = 25;
  long inconsistent_plain = 0, inconsistent_now = 0, cases = 0;
  for (int step = 0; step < 400; ++step) {
    // touchdown measured at a control tick 10 ms after the plan grid, by accumulated 2 ms ticks, then one gait cycle later
    double tick = 0.0;
    for (int i = 0; i < 2 * (1000 + 30 * step) + 5 + 10 * (step % 3); ++i) tick += 0.002;  // ends 10 ms after a 20 ms grid point
    const double change = tick + 0.5 + 0.6;
    std::set<long> stage_plain, stage_now;
    for (int p = 0; p < N - 1; ++p) {  // every plan that sees the change, started on the 20 ms grid two ways
      const long n0 = std::lround((change - 0.5 * dt) / dt) - N + 1 + p;
      for (const double t0 : {1.0 + static_cast<double>(n0 - 50) * dt, [&] { double a = 1.0; for (long i = 50; i < n0; ++i) a += dt; return a; }()}) {
        for (int k = 0; k < N; ++k) {
          if (t0 + (k + 0.5) * dt >= change) {  // the plain midpoint
            stage_plain.insert(std::lround(t0 / dt) + k);
            break;
          }
        }
        for (int k = 0; k < N; ++k)
          if (hc::mpc::stageSampleTime(t0, k, N, dt) >= change) {
            stage_now.insert(std::lround(t0 / dt) + k);
            break;
          }
      }
    }
    ++cases;
    inconsistent_plain += stage_plain.size() > 1;
    inconsistent_now += stage_now.size() > 1;
    EXPECT_EQ(stage_now.size(), 1u) << "step " << step;
    if (!stage_now.empty()) {
      EXPECT_NEAR(static_cast<double>(*stage_now.begin()) * dt, change - 0.5 * dt, 1e-6);  // counted from the stage it halves
    }
  }
  std::printf("  [stage sampling] %ld changes on a midpoint: plain midpoint inconsistent in %ld, with the offset in %ld\n", cases, inconsistent_plain, inconsistent_now);
  EXPECT_GT(inconsistent_plain, 0) << "the test does not reproduce the round-off it guards against";
}
