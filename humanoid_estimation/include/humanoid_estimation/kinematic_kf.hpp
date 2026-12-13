// Contact-aided linear Kalman filter for the floating base (PLAN §6.8, MATHEMATICS §12; M5). Inputs are
// the G1's sensors only: joint encoders (q, dq), the pelvis IMU (orientation quaternion (w, x, y, z),
// gyroscope and accelerometer in the IMU frame) and the controller's contact set (the G1 has no foot
// force sensors, D-030). Ground truth is used only for initialization and evaluation.
//
//   state  x = (p_b, v_b, p_L, p_R) in the world frame (12)
//   orientation R_b and body angular velocity w_b come directly from the IMU (rotated by the IMU's fixed
//   mounting rotation; the G1 rev_1_0 pelvis IMU has none)
//   prediction: a_b = R_b (f_b - w_b x (w_b x r_imu)) + g   (accelerometer specific force at the IMU point
//               r_imu; the w_dot x r term is neglected and covered by the process noise)
//   stance foot i (measurements):  p_i - p_b = R_b fk_i(q_j)               (kinematics)
//                                  v_b = -R_b (w_b x fk_i + J_i(q_j) dq_j)  (foot at rest)
//                                  p_i,z = ground height                    (flat ground; D-034)
//   swing foot: large process noise, no measurement; at touchdown its position is re-initialized from the
//   kinematics (no jump of the base estimate).
// No heap allocation after construction (fixed-capacity matrices); one pinocchio::Data owned.
#pragma once

#include "humanoid_common/types.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/multibody/data.hpp>

#include <Eigen/Core>

#include <array>

namespace hc::estimation {

struct KfSettings {
  double accel_noise = 1.0;          // base acceleration process noise [m/s^2] (std, per step: sigma^2 dt)
  double foot_noise_stance = 0.01;   // stance foot position random walk [m/sqrt(s)] (micro-slip)
  double foot_noise_swing = 10.0;    // swing foot [m/sqrt(s)] (unconstrained)
  double kin_pos_noise = 0.003;      // foot position relative to the base [m] (encoders, model)
  double kin_vel_noise = 0.05;       // base velocity from a stance foot [m/s]
  double height_noise = 0.005;       // stance foot height = ground height [m]
  double ground_height = 0.0;        // flat ground [m]
};

class KinematicKf {
 public:
  KinematicKf(const model::RobotModel& robot, KfSettings settings = {});
  // Initialize at base position p_b and velocity v_b (world) with the feet from this observation's kinematics.
  void reset(const Eigen::Vector3d& p_b, const Eigen::Vector3d& v_b, const common::RobotObservation& obs);
  // Predict over dt with the IMU, then update with the stance feet (contact = the controller's contact set).
  void update(const common::RobotObservation& obs, const std::array<bool, 2>& contact, double dt);
  // Estimated state in Pinocchio conventions (q: base position, quaternion (x, y, z, w), joints; v: LOCAL
  // base linear and angular velocity, joint velocities), Source::Estimated.
  const common::RobotState& state() const { return st_; }
  const Eigen::Vector3d& footPosition(int i) const { return foot_[static_cast<std::size_t>(i)]; }
  const Eigen::Matrix<double, 12, 12>& covariance() const { return P_; }

 private:
  void kinematics(const common::RobotObservation& obs);  // fk_, Jdq_ in the base frame
  void publish(const common::RobotObservation& obs);

  const model::RobotModel& robot_;
  KfSettings s_;
  pinocchio::Data data_;
  Eigen::Matrix3d R_bi_ = Eigen::Matrix3d::Identity();  // IMU frame -> base frame
  Eigen::Vector3d r_imu_ = Eigen::Vector3d::Zero();     // IMU position in the base frame
  Eigen::Matrix<double, 12, 1> x_ = Eigen::Matrix<double, 12, 1>::Zero();
  Eigen::Matrix<double, 12, 12> P_ = Eigen::Matrix<double, 12, 12>::Identity();
  Eigen::Matrix3d R_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d w_ = Eigen::Vector3d::Zero();
  std::array<Eigen::Vector3d, 2> fk_{}, vrel_{}, foot_{};
  std::array<bool, 2> contact_prev_{{true, true}};
  Eigen::VectorXd q_fk_, v_fk_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> J_;
  common::RobotState st_;
};

}  // namespace hc::estimation
