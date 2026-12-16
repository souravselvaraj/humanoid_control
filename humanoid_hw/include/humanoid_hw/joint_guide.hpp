// The joint-by-joint part of the read-only session (docs/HARDWARE_READONLY.md): the operator moves one named joint by hand in
// its positive direction, and this decides from the states alone which joint reacted, and with which sign. No DDS here.
#pragma once

#include <Eigen/Core>

#include <cmath>
#include <string>
#include <vector>

namespace hc::hw {

struct JointInstruction {
  const char* joint;
  const char* positive;  // what a positive angle looks like, from the URDF (the robot's own left, right, forward)
};
// The 23 joints in slot order.
inline const std::vector<JointInstruction>& jointInstructions() {
  static const std::vector<JointInstruction> v = {
      {"left_hip_pitch_joint", "left leg backward"},          {"left_hip_roll_joint", "left leg outward (to the robot's left)"},
      {"left_hip_yaw_joint", "left toes to the robot's left"}, {"left_knee_joint", "bend the left knee"},
      {"left_ankle_pitch_joint", "left toes down"},           {"left_ankle_roll_joint", "left edge of the left sole up"},
      {"right_hip_pitch_joint", "right leg backward"},        {"right_hip_roll_joint", "right leg inward (to the robot's left)"},
      {"right_hip_yaw_joint", "right toes to the robot's left"}, {"right_knee_joint", "bend the right knee"},
      {"right_ankle_pitch_joint", "right toes down"},         {"right_ankle_roll_joint", "left edge of the right sole up"},
      {"waist_yaw_joint", "torso to the robot's left"},       {"left_shoulder_pitch_joint", "left arm backward"},
      {"left_shoulder_roll_joint", "left arm outward (to the robot's left)"}, {"left_shoulder_yaw_joint", "left forearm (pointing forward) to the robot's left"},
      {"left_elbow_joint", "left forearm down"},              {"left_wrist_roll_joint", "left edge of the left hand up"},
      {"right_shoulder_pitch_joint", "right arm backward"},   {"right_shoulder_roll_joint", "right arm inward (to the robot's left)"},
      {"right_shoulder_yaw_joint", "right forearm (pointing forward) to the robot's left"}, {"right_elbow_joint", "right forearm down"},
      {"right_wrist_roll_joint", "left edge of the right hand up"}};
  return v;
}

class JointGuide {
 public:
  enum class Verdict { Correct, WrongSign, OtherJoint, NoMotion };
  struct Result {
    Verdict verdict = Verdict::NoMotion;
    int moved = -1;          // the joint that moved most (index in the given joint order)
    double excursion = 0.0;  // its signed excursion from the start [rad]
    double second = 0.0;     // the next largest excursion of any other joint: how clean the test was
    double velocity_agrees = 0.0;  // share of the samples in which dq has the sign of the change of q (the joint that moved)
  };
  // min_motion: excursions below this are no motion [rad].
  explicit JointGuide(double min_motion = 0.05) : min_motion_(min_motion) {}
  void start(const Eigen::VectorXd& q) {
    q0_ = last_ = q;
    low_ = high_ = Eigen::VectorXd::Zero(q.size());
    agree_ = count_ = Eigen::VectorXd::Zero(q.size());
  }
  void sample(const Eigen::VectorXd& q, const Eigen::VectorXd& dq) {
    low_ = low_.cwiseMin(q - q0_);
    high_ = high_.cwiseMax(q - q0_);
    for (Eigen::Index j = 0; j < q.size(); ++j)
      if (std::abs(q(j) - last_(j)) > 2e-4) {
        ++count_(j);
        agree_(j) += (q(j) - last_(j)) * dq(j) > 0.0;
      }
    last_ = q;
  }
  Result finish(int expected) const {
    const Eigen::VectorXd size = high_.cwiseMax(-low_);
    Result r;
    Eigen::Index k = 0;
    const double largest = size.maxCoeff(&k);
    Eigen::VectorXd others = size;
    others(k) = 0.0;
    r.second = others.maxCoeff();
    if (largest < min_motion_) return r;
    r.moved = static_cast<int>(k);
    r.excursion = high_(k) >= -low_(k) ? high_(k) : low_(k);
    r.velocity_agrees = count_(k) > 0 ? agree_(k) / count_(k) : 0.0;
    r.verdict = r.moved != expected ? Verdict::OtherJoint : r.excursion > 0.0 ? Verdict::Correct : Verdict::WrongSign;
    return r;
  }

 private:
  double min_motion_;
  Eigen::VectorXd q0_, last_, low_, high_, agree_, count_;
};

}  // namespace hc::hw
