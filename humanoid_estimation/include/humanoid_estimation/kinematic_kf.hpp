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
// Robustness (D-040): the prediction interval comes from the observations' time stamps; invalid, repeated or
// out-of-order observations are not used; every decomposition is checked; a non-finite result is rolled back;
// each stance foot's measurement block passes a chi^2 innovation gate (no latching); contact confidence scales
// the measurement noise.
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
  // Robustness (review finding 6, D-040).
  double max_dt = 0.02;              // [s] largest gap between consecutive accepted observations; beyond: invalid until reset
  double gate_chi2 = 24.32;          // per-foot innovation gate: chi^2(7 dof) at 0.999 (3 position + 3 velocity + 1 height)
  double min_confidence = 0.1;       // contact confidence below this: the foot is treated as swinging
  double max_velocity_std = 0.5;     // [m/s] estimate invalid when a base velocity standard deviation exceeds this
};

// Why the last update() did not use its observation (static strings; "" = used).
struct KfStatus {
  bool initialized = false;
  bool valid = false;                // state().valid
  const char* rejected = "";         // "not initialized" | "invalid observation" | "non-increasing time stamp" |
                                     // "observation gap" | "non-finite update"
  long accepted = 0, rejected_count = 0;
  long decomposition_failures = 0;   // innovation covariance not positive definite: that update skipped
  std::array<long, 2> gated{{0, 0}}; // per foot: measurement blocks rejected by the innovation gate
  std::array<double, 2> nis{{0.0, 0.0}};  // last normalized innovation squared per foot (0: not measured)
  double max_nis = 0.0;              // largest NIS of a measured foot since reset (diagnostics)
};

class KinematicKf {
 public:
  KinematicKf(const model::RobotModel& robot, KfSettings settings = {});
  // Initialize at base position p_b and velocity v_b (world) with the feet from this observation's kinematics.
  void reset(const Eigen::Vector3d& p_b, const Eigen::Vector3d& v_b, const common::RobotObservation& obs);
  // Predict with the IMU over the time since the last accepted observation (from the observations' own time
  // stamps), then update with the feet in contact. confidence: per foot in [0, 1] from the controller's contact
  // set (the G1 has no foot force sensors); below min_confidence a foot is swinging, otherwise its measurement
  // noise is scaled by 1 / confidence. An observation that is invalid (sizes, NaN/Inf, IMU quaternion), not newer
  // than the last accepted one, or after a gap > max_dt is not used (status().rejected); the state keeps its
  // time stamp, so its age grows. Each stance foot's measurement block is gated on its normalized innovation.
  void update(const common::RobotObservation& obs, const std::array<double, 2>& confidence);
  // Estimated state in Pinocchio conventions (q: base position, quaternion (x, y, z, w), joints; v: LOCAL
  // base linear and angular velocity, joint velocities), Source::Estimated, t_ns = the time stamp of the last
  // accepted observation (never the caller's clock). valid: initialized, finite, not after a gap, base
  // velocity standard deviation <= max_velocity_std.
  const common::RobotState& state() const { return st_; }
  const KfStatus& status() const { return status_; }
  const Eigen::Vector3d& footPosition(int i) const { return foot_[static_cast<std::size_t>(i)]; }
  const Eigen::Matrix<double, 12, 12>& covariance() const { return P_; }
  // Fault injection (tests): overwrite the covariance (e.g. indefinite, to exercise the decomposition check).
  void injectCovariance(const Eigen::Matrix<double, 12, 12>& P) { P_ = P; }

 private:
  void kinematics(const common::RobotObservation& obs);  // fk_, Jdq_ in the base frame
  void publish(const common::RobotObservation& obs);
  bool observationValid(const common::RobotObservation& obs) const;
  void reject(const char* why);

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
  KfStatus status_;
  std::int64_t last_t_ns_ = 0;
  bool gap_ = false;  // an observation gap > max_dt: invalid until reset
  Eigen::Matrix<double, 12, 1> x_backup_;
  Eigen::Matrix<double, 12, 12> P_backup_;
};

}  // namespace hc::estimation
