// PlanDynamics (D-064): the joint torques implied by an MPC plan.
#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mpc/plan_dynamics.hpp"

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <gtest/gtest.h>

#include <string>
#include <vector>

using namespace hc;
using Eigen::VectorXd;

namespace {
const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  return r;
}
}  // namespace

// D-064: joint torques implied by a plan. Standing at rest with the gravity-compensating wrenches they are the static torques
// g(q) - J^T w, and the unactuated rows balance. A plan that asks a knee for more than its limit is seen, at its stage.
TEST(PlanDynamics, StaticTorquesAndADemandBeyondTheLimit) {
  const auto& m = robot().model();
  const int N = 10, nj = model::RobotModel::kNj;
  const VectorXd q = robot().standingConfiguration(-0.25, 0.5, 0.2);
  mpc::CentroidalOcp ocp(robot(), mpc::CentroidalSettings{});
  const VectorXd x = mpc::CentroidalOcp::stateFromConfiguration(q);
  const VectorXd u = ocp.gravityCompensation(x);
  std::vector<VectorXd> xs(static_cast<std::size_t>(N + 1), x), us(static_cast<std::size_t>(N), u);
  mpc::PlanDynamics pd(robot(), N);
  const mpc::PlanTorques& t = pd.evaluate(xs, us, 0.02);
  pinocchio::Data d(m);
  VectorXd g = pinocchio::computeGeneralizedGravity(m, d, q);
  pinocchio::computeJointJacobians(m, d, q);
  pinocchio::updateFramePlacements(m, d);
  for (int i = 0; i < 2; ++i) {
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, m.nv);
    pinocchio::getFrameJacobian(m, d, robot().soleFrame(static_cast<model::Side>(i)), pinocchio::LOCAL_WORLD_ALIGNED, J);
    g -= J.transpose() * u.segment<6>(6 * i);
  }
  ASSERT_EQ(t.stages, N - 1);
  for (int k = 0; k < N - 1; ++k) {
    EXPECT_LT((pd.torque(k) - g.tail(nj)).lpNorm<Eigen::Infinity>(), 1e-9);
    EXPECT_LT(t.base_residual[static_cast<std::size_t>(k)], 1e-9);
  }
  EXPECT_LT(t.max_ratio, 0.5);
  // Balanced base acceleration: the same static torques, and for any wrench the unactuated rows vanish; the torques are
  // those of the forward dynamics' own acceleration (ABA with the wrenches as external forces).
  mpc::PlanDynamics pb(robot(), N);
  pb.base_acceleration = mpc::BaseAcceleration::Balanced;
  pb.evaluate(xs, us, 0.02);
  EXPECT_LT((pb.torque(3) - g.tail(nj)).lpNorm<Eigen::Infinity>(), 1e-9);
  std::vector<VectorXd> us2 = us;
  for (auto& w : us2) w.segment<6>(0) += (Eigen::Matrix<double, 6, 1>() << 15.0, -10.0, 40.0, 1.0, 2.0, -0.5).finished();
  const mpc::PlanTorques& tb = pb.evaluate(xs, us2, 0.02);
  EXPECT_LT(tb.max_base_residual, 1e-9);
  {
    pinocchio::Data da(m);
    pinocchio::computeJointJacobians(m, da, q);
    pinocchio::updateFramePlacements(m, da);
    VectorXd tau = VectorXd::Zero(m.nv);
    tau.tail(nj) = pb.torque(3);
    for (int i = 0; i < 2; ++i) {
      Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, m.nv);
      pinocchio::getFrameJacobian(m, da, robot().soleFrame(static_cast<model::Side>(i)), pinocchio::LOCAL_WORLD_ALIGNED, J);
      tau += J.transpose() * us2[3].segment<6>(6 * i);
    }
    const VectorXd acc = pinocchio::aba(m, da, q, VectorXd::Zero(m.nv), tau);
    EXPECT_LT(acc.tail(nj).lpNorm<Eigen::Infinity>(), 1e-6);  // the plan's joints do not accelerate
    EXPECT_GT(acc.head<6>().norm(), 0.5);                     // the base does
  }
  // Stage 6 loads the left foot with six times the weight: beyond some joint's limit, and no longer in balance.
  us[6](2) = 6.0 * robot().mass() * 9.81;
  const mpc::PlanTorques& t2 = pd.evaluate(xs, us, 0.02);
  EXPECT_GT(t2.max_ratio, 1.0);
  EXPECT_EQ(t2.max_stage, 6);
  EXPECT_GT(t2.max_base_residual, 1.0);
}
