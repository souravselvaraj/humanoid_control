#include "humanoid_model/robot_model.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <cmath>
#include <stdexcept>

namespace hc::model {

RobotModel::RobotModel(const std::string& urdf_path, double armature) {
  pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(), model_);
  if (model_.nq != kNq || model_.nv != kNv || model_.njoints != 2 + kNj)
    throw std::runtime_error("RobotModel: expected nq = 30, nv = 29, 23 actuated joints in " + urdf_path);
  for (int s = 0; s < 2; ++s) {
    const std::string link = s == 0 ? "left_ankle_roll_link" : "right_ankle_roll_link";
    if (!model_.existFrame(link)) throw std::runtime_error("RobotModel: missing frame " + link);
    const pinocchio::FrameIndex body = model_.getFrameId(link);
    const pinocchio::Frame& f = model_.frames[body];
    const pinocchio::SE3 offset(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.035, 0.0, -0.035));
    sole_[s] = model_.addFrame(pinocchio::Frame(s == 0 ? "left_sole" : "right_sole", f.parentJoint, body,
                                                f.placement * offset, pinocchio::OP_FRAME));
  }
  if (armature < 0.0) throw std::invalid_argument("RobotModel: armature must be >= 0");
  model_.armature.setZero();
  model_.armature.tail(kNj).setConstant(armature);
  mass_ = pinocchio::computeTotalMass(model_);
  limits_.q_min = model_.lowerPositionLimit.tail(kNj);
  limits_.q_max = model_.upperPositionLimit.tail(kNj);
  limits_.v_max = model_.velocityLimit.tail(kNj);
  limits_.effort = model_.effortLimit.tail(kNj);
  for (int j = 2; j < model_.njoints; ++j) joint_names_.push_back(model_.names[static_cast<std::size_t>(j)]);
}

int RobotModel::jointIndexQ(const std::string& name) const {
  if (!model_.existJointName(name)) throw std::runtime_error("RobotModel: unknown joint " + name);
  return model_.joints[model_.getJointId(name)].idx_q();
}

Eigen::VectorXd RobotModel::standingConfiguration(double hip_pitch, double knee, double shoulder_roll) const {
  Eigen::VectorXd q = pinocchio::neutral(model_);  // base at origin, quaternion (0, 0, 0, 1)
  q(jointIndexQ("left_shoulder_roll_joint")) = shoulder_roll;    // outward for the left arm: +
  q(jointIndexQ("right_shoulder_roll_joint")) = -shoulder_roll;  // mirrored (checked in test_robot_model)
  pinocchio::Data data(model_);
  for (const char* side : {"left", "right"}) {
    const std::string s(side);
    q(jointIndexQ(s + "_hip_pitch_joint")) = hip_pitch;
    q(jointIndexQ(s + "_knee_joint")) = knee;
    const int ia = jointIndexQ(s + "_ankle_pitch_joint");
    const pinocchio::FrameIndex sole = soleFrame(s == "left" ? Side::Left : Side::Right);
    // The leg pitch chain is planar (all roll/yaw joints zero): flatten the sole by Newton on the
    // pitch angle of its rotation, theta = atan2(R(0,2), R(0,0)) for R = R_y(theta).
    for (int it = 0; it < 20; ++it) {
      pinocchio::framesForwardKinematics(model_, data, q);
      const Eigen::Matrix3d& R = data.oMf[sole].rotation();
      const double theta = std::atan2(R(0, 2), R(0, 0));
      if (std::abs(theta) < 1e-14) break;
      q(ia) -= theta;
    }
  }
  pinocchio::framesForwardKinematics(model_, data, q);
  const double z = std::min(data.oMf[soleFrame(Side::Left)].translation().z(), data.oMf[soleFrame(Side::Right)].translation().z());
  q(2) -= z;
  return q;
}

}  // namespace hc::model
