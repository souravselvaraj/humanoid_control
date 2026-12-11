// M0 smoke test: Pinocchio 4.1 (uv/cmeel wheel) loads the G1 23-DoF rev_1_0 URDF with a free-flyer
// root and produces the expected dimensions and basic mass-matrix properties.
#include <gtest/gtest.h>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Cholesky>

#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

namespace {

const std::string kUrdf = std::string(HC_ROBOTS_DIR) + "/g1_23dof/g1_23dof_rev_1_0.urdf";

// Independent check of the total mass: sum every <mass value="..."/> in the URDF text.
double sumUrdfMasses(const std::string& path) {
  std::ifstream file(path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  const std::string text = buffer.str();
  const std::regex mass_re(R"re(<mass\s+value\s*=\s*"([^"]+)")re");
  double total = 0.0;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), mass_re); it != std::sregex_iterator(); ++it) {
    total += std::stod((*it)[1].str());
  }
  return total;
}

pinocchio::Model loadModel() {
  pinocchio::Model model;
  pinocchio::urdf::buildModel(kUrdf, pinocchio::JointModelFreeFlyer(), model);
  return model;
}

}  // namespace

TEST(SmokePinocchio, DimensionsMatchG1With23ActuatedJoints) {
  const pinocchio::Model model = loadModel();
  // Free-flyer: 7 configuration coordinates (p, quaternion xyzw), 6 velocity coordinates.
  EXPECT_EQ(model.nq, 30);
  EXPECT_EQ(model.nv, 29);
  // joints: universe + root free-flyer + 23 revolute joints.
  ASSERT_EQ(model.njoints, 25);
  EXPECT_EQ(model.names[1], "root_joint");

  // Joint order in the Pinocchio model (depth-first). Hardware slots are mapped by name later.
  const std::vector<std::string> expected = {
      "left_hip_pitch_joint",      "left_hip_roll_joint",       "left_hip_yaw_joint",
      "left_knee_joint",           "left_ankle_pitch_joint",    "left_ankle_roll_joint",
      "right_hip_pitch_joint",     "right_hip_roll_joint",      "right_hip_yaw_joint",
      "right_knee_joint",          "right_ankle_pitch_joint",   "right_ankle_roll_joint",
      "waist_yaw_joint",           "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
      "left_shoulder_yaw_joint",   "left_elbow_joint",          "left_wrist_roll_joint",
      "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
      "right_elbow_joint",         "right_wrist_roll_joint"};
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(model.names[i + 2], expected[i]) << "joint index " << i;
    EXPECT_EQ(model.joints[i + 2].nq(), 1);
    EXPECT_EQ(model.joints[i + 2].nv(), 1);
  }

  for (const char* frame : {"left_ankle_roll_link", "right_ankle_roll_link", "imu_in_pelvis", "pelvis"}) {
    EXPECT_TRUE(model.existFrame(frame)) << frame;
  }
}

// Pinocchio's CMake target adds -fopenmp; Eigen must still never spawn threads in our code (D-008).
TEST(SmokePinocchio, EigenIsSingleThreadedDespiteOpenMpFlags) {
#ifndef EIGEN_DONT_PARALLELIZE
  FAIL() << "EIGEN_DONT_PARALLELIZE must be defined for all project targets";
#endif
  EXPECT_EQ(Eigen::nbThreads(), 1);
}

TEST(SmokePinocchio, TotalMassMatchesUrdfText) {
  const pinocchio::Model model = loadModel();
  const double urdf_mass = sumUrdfMasses(kUrdf);
  const double model_mass = pinocchio::computeTotalMass(model);
  // Pure summation of the same numbers: agreement to floating-point rounding is expected.
  EXPECT_NEAR(model_mass, urdf_mass, 1e-9 * urdf_mass);
  EXPECT_NEAR(model_mass, 32.107, 5e-4);  // value observed during planning (Pinocchio 3.9)
}

TEST(SmokePinocchio, MassMatrixIsSymmetricPositiveDefinite) {
  const pinocchio::Model model = loadModel();
  pinocchio::Data data(model);
  const Eigen::VectorXd q = pinocchio::neutral(model);
  pinocchio::crba(model, data, q, pinocchio::Convention::WORLD);
  // crba fills the upper triangle only.
  Eigen::MatrixXd M = data.M;
  M.triangularView<Eigen::StrictlyLower>() = M.transpose().triangularView<Eigen::StrictlyLower>();

  const double scale = M.norm();
  EXPECT_LE((M - M.transpose()).norm(), 1e-12 * scale);
  Eigen::LLT<Eigen::MatrixXd> llt(M);
  EXPECT_EQ(llt.info(), Eigen::Success);

  // Free-flyer with LOCAL base velocity: the linear-linear block equals m * I_3.
  const double m = pinocchio::computeTotalMass(model);
  EXPECT_LE((M.topLeftCorner<3, 3>() - m * Eigen::Matrix3d::Identity()).norm(), 1e-9 * m);
}
