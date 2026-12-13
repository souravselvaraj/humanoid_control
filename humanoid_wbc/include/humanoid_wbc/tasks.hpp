// Concrete reusable tasks. Each computes a desired acceleration-level quantity from a PD law on its
// reference and fills A z = b (MATHEMATICS §11). Any frame of the model can be used (feet, hands, torso,
// base): no upper/lower-body distinction.
#pragma once

#include "humanoid_wbc/task.hpp"

#include <pinocchio/spatial/se3.hpp>

namespace hc::wbc {

// Position of a frame's origin (world): J_lin a + Jdot_lin v = a_ref + kp (p_ref - p) + kd (v_ref - v).
class FramePositionTask final : public Task {
 public:
  FramePositionTask(const std::string& name, const pinocchio::Model& m, const std::string& frame, double p_gain, double d_gain);
  void update(const WbcState& s) override;
  Eigen::Vector3d p_ref = Eigen::Vector3d::Zero(), v_ref = Eigen::Vector3d::Zero(), a_ref = Eigen::Vector3d::Zero();
  double kp, kd;
  Eigen::Vector3d error = Eigen::Vector3d::Zero();  // p_ref - p at the last update (diagnostics)
  pinocchio::FrameIndex frame() const { return frame_; }

 private:
  pinocchio::FrameIndex frame_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> J_;
};

// Orientation of a frame (world axes): J_ang a + Jdot_ang v = w_dot_ref + kp log3(R_ref R^T) + kd (w_ref - w).
class FrameOrientationTask final : public Task {
 public:
  FrameOrientationTask(const std::string& name, const pinocchio::Model& m, const std::string& frame, double p_gain, double d_gain);
  void update(const WbcState& s) override;
  Eigen::Matrix3d R_ref = Eigen::Matrix3d::Identity();
  Eigen::Vector3d w_ref = Eigen::Vector3d::Zero(), dw_ref = Eigen::Vector3d::Zero();
  double kp, kd;
  Eigen::Vector3d error = Eigen::Vector3d::Zero();

 private:
  pinocchio::FrameIndex frame_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> J_;
};

// Centre of mass (world): J_c a + Jdot_c v = c_ddot_ref + kp (c_ref - c) + kd (c_dot_ref - c_dot).
class ComTask final : public Task {
 public:
  ComTask(const std::string& name, double p_gain, double d_gain) : Task(name, 3), kp(p_gain), kd(d_gain) {}
  void update(const WbcState& s) override;
  Eigen::Vector3d c_ref = Eigen::Vector3d::Zero(), dc_ref = Eigen::Vector3d::Zero(), ddc_ref = Eigen::Vector3d::Zero();
  double kp, kd;
  Eigen::Vector3d error = Eigen::Vector3d::Zero();
};

// Centroidal momentum rate [linear; angular] (Pinocchio h_G = A_G v):
//   A_G a + Adot_G v = hdot_ref + K (h_ref - h)      (K per row; e.g. damp the angular momentum)
class MomentumTask final : public Task {
 public:
  explicit MomentumTask(const std::string& name) : Task(name, 6) {}
  void update(const WbcState& s) override;
  Eigen::Matrix<double, 6, 1> hdot_ref = Eigen::Matrix<double, 6, 1>::Zero(), h_ref = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> gain = Eigen::Matrix<double, 6, 1>::Zero();
};

// Joint posture on a subset of the actuated joints (indices into the actuated joints, model order):
//   a_j = ddq_ref + kp (q_ref - q) + kd (dq_ref - dq).
class PostureTask final : public Task {
 public:
  PostureTask(const std::string& name, std::vector<int> joints, double p_gain, double d_gain);
  void update(const WbcState& s) override;
  Eigen::VectorXd q_ref, dq_ref, ddq_ref;  // sized to the subset
  double kp, kd;
  const std::vector<int>& joints() const { return joints_; }

 private:
  std::vector<int> joints_;
};

// Contact wrench of one contact: lambda_i = lambda_ref (inactive contact: the task contributes nothing).
class WrenchTask final : public Task {
 public:
  WrenchTask(const std::string& name, int contact_index, int dim) : Task(name, dim), contact(contact_index), lambda_ref(Eigen::VectorXd::Zero(dim)) {}
  void update(const WbcState& s) override;
  int contact;
  Eigen::VectorXd lambda_ref;
};

// Joint torque: tau = tau_ref (minimization with tau_ref = 0).
class TorqueTask final : public Task {
 public:
  TorqueTask(const std::string& name, int nj) : Task(name, nj), tau_ref(Eigen::VectorXd::Zero(nj)) {}
  void update(const WbcState& s) override;
  Eigen::VectorXd tau_ref;
};

// Generalized acceleration regularization: a = 0.
class AccelerationTask final : public Task {
 public:
  AccelerationTask(const std::string& name, int nv) : Task(name, nv) {}
  void update(const WbcState& s) override;
};

}  // namespace hc::wbc
