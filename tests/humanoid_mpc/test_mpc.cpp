// humanoid_mpc: the MPC <-> WBC wrench and momentum conventions against Pinocchio's dynamics, policy
// sampling and validity, and the runner on the standing problem.
#include "humanoid_mpc/centroidal_mpc.hpp"
#include "humanoid_mpc/policy.hpp"
#include "humanoid_planning/gait_planner.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <Eigen/Cholesky>
#include <gtest/gtest.h>

#include <random>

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
