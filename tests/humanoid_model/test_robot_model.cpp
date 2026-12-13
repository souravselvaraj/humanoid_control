// G1 model loading, conventions and the standing reference (M2 items; Pinocchio-MuJoCo agreement pending).
#include <gtest/gtest.h>

#include "humanoid_model/conventions.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/data.hpp>

#include <cmath>

using namespace hc;

namespace {
const std::string kUrdf = std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf";
}

TEST(RobotModel, DimensionsJointsAndLimits) {
  const model::RobotModel robot(kUrdf);
  EXPECT_EQ(robot.model().nq, 30);
  EXPECT_EQ(robot.model().nv, 29);
  ASSERT_EQ(robot.jointNames().size(), 23u);
  EXPECT_EQ(robot.jointNames().front(), "left_hip_pitch_joint");
  EXPECT_NEAR(robot.mass(), 32.11, 0.01);  // rev_1_0 (PLAN.md §2: 32.11 kg)
  const auto& L = robot.limits();
  ASSERT_EQ(L.q_min.size(), 23);
  EXPECT_TRUE((L.q_min.array() < L.q_max.array()).all());
  EXPECT_TRUE((L.v_max.array() >= 20.0).all());  // URDF motor velocity limits 20-37 rad/s
  // Knee limits from the URDF (lower -0.087267, upper 2.8798).
  const int knee = robot.jointIndexQ("left_knee_joint") - 7;
  EXPECT_DOUBLE_EQ(L.q_min(knee), -0.087267);
  EXPECT_DOUBLE_EQ(L.q_max(knee), 2.8798);
}

TEST(RobotModel, QuaternionConvertersRoundTrip) {
  const Eigen::Vector4d wxyz(0.5, -0.1, 0.7, 0.2);
  const Eigen::Vector4d xyzw = model::xyzwFromWxyz(wxyz);
  EXPECT_EQ(xyzw, Eigen::Vector4d(-0.1, 0.7, 0.2, 0.5));
  EXPECT_EQ(model::wxyzFromXyzw(xyzw), wxyz);
}

TEST(RobotModel, StandingConfigurationHasFlatSolesOnTheGround) {
  const model::RobotModel robot(kUrdf);
  const Eigen::VectorXd q = robot.standingConfiguration();
  pinocchio::Data data(robot.model());
  pinocchio::framesForwardKinematics(robot.model(), data, q);
  for (auto side : {model::Side::Left, model::Side::Right}) {
    const auto& M = data.oMf[robot.soleFrame(side)];
    EXPECT_LE((M.rotation() - Eigen::Matrix3d::Identity()).norm(), 1e-10);
    EXPECT_NEAR(M.translation().z(), 0.0, 1e-12);
  }
  const auto& pl = data.oMf[robot.soleFrame(model::Side::Left)].translation();
  const auto& pr = data.oMf[robot.soleFrame(model::Side::Right)].translation();
  EXPECT_GT(pl.y(), 0.05);  // left foot on +y
  EXPECT_LT(pr.y(), -0.05);
  // CoM between the feet and within the sole x-extent (static standing is possible).
  const Eigen::Vector3d c = pinocchio::centerOfMass(robot.model(), data, q);
  RecordProperty("com", std::to_string(c.x()) + " " + std::to_string(c.y()) + " " + std::to_string(c.z()));
  RecordProperty("sole_x", std::to_string(pl.x()));
  EXPECT_LE(std::abs(c.x() - pl.x()), 0.085 * 0.85);
  EXPECT_LE(std::abs(c.y()), 0.01);
  EXPECT_GT(c.z(), 0.4);
}

TEST(RobotModel, StandingShoulderRollAbductsBothArmsOutward) {
  const model::RobotModel robot(kUrdf);
  pinocchio::Data d0(robot.model()), d1(robot.model());
  pinocchio::framesForwardKinematics(robot.model(), d0, robot.standingConfiguration());
  pinocchio::framesForwardKinematics(robot.model(), d1, robot.standingConfiguration(-0.25, 0.5, 0.2));
  for (const char* side : {"left", "right"}) {
    const auto f = robot.model().getFrameId(std::string(side) + "_elbow_link");
    ASSERT_LT(f, robot.model().nframes);
    EXPECT_GT(std::abs(d1.oMf[f].translation().y()), std::abs(d0.oMf[f].translation().y()) + 0.01) << side;
  }
}
