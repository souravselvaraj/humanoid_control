// G1 23-DoF rigid-body model (Pinocchio is the authoritative dynamics model; MuJoCo is only the plant).
// Free-flyer root: nq = 30 (base position, base quaternion (x,y,z,w), 23 joints), nv = 29 (base LOCAL
// [v; w], 23 joints). Joint order is the Pinocchio model order; hardware slots are mapped by name
// elsewhere (M12). Sole frames (PLAN.md §6.3, simulation geometry): reference point (0.035, 0, -0.035)
// in each ankle_roll_link, axes parallel to that link.
#pragma once

#include <pinocchio/multibody/model.hpp>

#include <Eigen/Core>

#include <string>
#include <vector>

namespace hc::model {

enum class Side { Left = 0, Right = 1 };

struct JointLimits {   // actuated joints, Pinocchio order (size 23), from the URDF
  Eigen::VectorXd q_min, q_max, v_max, effort;
};

class RobotModel {
 public:
  static constexpr int kNq = 30, kNv = 29, kNj = 23;

  // Throws std::runtime_error if the URDF does not give the expected 23-DoF structure.
  explicit RobotModel(const std::string& urdf_path);

  const pinocchio::Model& model() const { return model_; }
  pinocchio::FrameIndex soleFrame(Side s) const { return sole_[static_cast<int>(s)]; }
  double mass() const { return mass_; }
  const JointLimits& limits() const { return limits_; }
  const std::vector<std::string>& jointNames() const { return joint_names_; }
  int jointIndexQ(const std::string& name) const;  // index into q (>= 7), throws if unknown

  // Standing reference (a chosen posture, not a robot parameter; D-019): given hip pitch and knee,
  // the ankle pitch of each leg is solved by forward kinematics so that the sole is flat; all other
  // joints are zero; the base is at x = y = 0 with identity orientation and its height puts the soles
  // on z = 0.
  Eigen::VectorXd standingConfiguration(double hip_pitch = -0.25, double knee = 0.5) const;

 private:
  pinocchio::Model model_;
  pinocchio::FrameIndex sole_[2];
  double mass_ = 0.0;
  JointLimits limits_;
  std::vector<std::string> joint_names_;
};

}  // namespace hc::model
