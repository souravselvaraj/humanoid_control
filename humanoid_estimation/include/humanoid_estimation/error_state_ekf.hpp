// Bias-aware, contact-aided error-state EKF for the floating base (MATHEMATICS §15, D-048). Sensors as the
// KinematicKf (encoders, pelvis IMU, the controller's contact confidence; no foot force sensors).
//
//   nominal state  R (base -> world, SO(3)), v, p (world), d_L, d_R (stance sole points, world), b_g, b_a (gyro and
//                  accelerometer biases, base axes = IMU axes rotated by the fixed mounting rotation)
//   error state    dx = (dtheta, dv, dp, dd_L, dd_R, db_g, db_a) in R^21, R = R_hat Exp(dtheta) (body-frame error)
//   propagation    w = w_m - b_g,  a = R (f_m - b_a - w x (w x r_imu)) + g   (IMU = inputs)
//   stance foot i  kinematics  R^T (d_i - p) = fk_i(q_j)                     (3 rows, body axes)
//                  at rest     R^T v + (w_m - b_g) x fk_i = -J_i(q_j) dq_j   (3 rows; the gyro bias enters here)
//                  flat ground d_i,z = ground height                         (1 row)
//                  flat sole   S^T Rfk_i^T R^T e_z = 0, S = [e_x e_y]       (2 rows: the stance sole's normal is vertical)
// The IMU's own orientation quaternion is used only to initialize R (with init_tilt_std, init_yaw_std): its constant
// offset is not observable from these measurements and, used as a white-noise measurement, would pass straight to
// the estimate (D-047). Tilt is then carried by the gyro and corrected through gravity (accelerometer) and the leg
// kinematics. Through gravity alone a horizontal accelerometer bias and a tilt are not separable while the base does
// not rotate, and two flat feet side by side fix the roll only; the flat-sole rows reference the tilt to the leg
// kinematics (error ~ the encoder offsets of the leg chain), which makes the tilt, the roll and pitch gyro biases and
// the accelerometer bias observable while standing (D-048).
// Optional: imu_orientation_noise > 0 adds the quaternion as a 3-row measurement (experiments only).
// Robustness as KinematicKf (D-040): time stamps, input checks, gap -> invalid, checked decompositions, rollback,
// per-foot chi^2 gate (7 rows), confidence-scaled noise. No heap allocation after construction.
#pragma once

#include "humanoid_common/types.hpp"
#include "humanoid_estimation/state_estimator.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/multibody/data.hpp>

#include <Eigen/Core>

#include <array>
#include <limits>

namespace hc::estimation {

struct EkfSettings {
  // Process noise, continuous-time densities.
  double gyro_noise = 1e-3;          // [rad/sqrt(s)] rate noise driving the orientation error
  double accel_noise = 1.0;          // [m/s^2/sqrt(Hz)] as KfSettings (also covers the neglected w_dot x r_imu)
  double gyro_bias_walk = 1e-4;      // [rad/s/sqrt(s)]
  double accel_bias_walk = 1e-3;     // [m/s^2/sqrt(s)]
  double foot_noise_stance = 0.01;   // [m/sqrt(s)] stance sole random walk (micro-slip)
  double foot_noise_swing = 10.0;    // [m/sqrt(s)]
  // Measurement noise (as KfSettings).
  double kin_pos_noise = 0.003;      // [m]
  double kin_vel_noise = 0.05;       // [m/s]
  double height_noise = 0.005;       // [m]
  double ground_height = 0.0;        // [m] flat ground (D-034)
  double sole_flat_noise = 0.01;     // [rad] stance sole tilt on flat ground (encoder offsets, sole compliance); <= 0: off
  // Initial uncertainty (reset). The biases start at zero.
  double init_tilt_std = 0.02;       // [rad] roll and pitch of the IMU quaternion
  double init_yaw_std = 0.01;        // [rad] (yaw is unobservable: it keeps the IMU's initial heading)
  double init_gyro_bias_std = 0.01;  // [rad/s]
  double init_accel_bias_std = 0.1;  // [m/s^2]
  double imu_orientation_noise = 0.0;  // [rad] > 0: the IMU quaternion as a measurement (experiments; default off)
  double imu_yaw_noise = 0.01;       // [rad] > 0: the IMU quaternion's heading only (1 row; its tilt is not used); D-048
  bool estimate_yaw_rate_bias = true;  // false: b_g,z stays at zero (weakly observable: base yaw against the feet)
  // Robustness (as KfSettings).
  double max_dt = 0.02;
  double gate_chi2 = 27.88;          // chi^2(9) at 0.999 (24.32 = chi^2(7) when sole_flat_noise <= 0)
  double min_confidence = 0.1;
  double max_velocity_std = 0.5;     // [m/s]
  double max_extrapolation = 0.01;   // [s] longest extrapolation across missing observations (D-050; simulation candidate)
  // Rolling stance foot (D-056): a stance sole whose angular rate (bias-corrected gyro + leg kinematics, |w_b + J_ang dq|)
  // exceeds roll_rate_threshold is not flat and not at rest: its flat-sole rows are dropped and its rest-velocity variance is
  // increased by (|w_foot| roll_lever)^2 (a sole rotating about an edge moves its reference point). inf: off.
  double roll_rate_threshold = std::numeric_limits<double>::infinity();  // [rad/s]
  double roll_lever = 0.1;           // [m] sole reference point to a rolling edge (half the sole length plus margin)
};

class ErrorStateEkf final : public StateEstimator {
 public:
  static constexpr int kNx = 21;
  static constexpr int kFootRows = 9;  // body position 3, rest velocity 3, height 1, flat sole 2
  static constexpr int kMaxMeas = 22;  // 2 feet x 9 + 3 (optional IMU orientation) + 1 (optional IMU heading)
  using Matrix = Eigen::Matrix<double, kNx, kNx>;
  using Vector = Eigen::Matrix<double, kNx, 1>;
  using MeasMatrix = Eigen::Matrix<double, Eigen::Dynamic, kNx, 0, kMaxMeas, kNx>;
  using MeasVector = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, kMaxMeas, 1>;

  ErrorStateEkf(const model::RobotModel& robot, EkfSettings settings = {});
  void reset(const Eigen::Vector3d& p_b, const Eigen::Vector3d& v_b, const common::RobotObservation& obs) override;
  void update(const common::RobotObservation& obs, const std::array<double, 2>& confidence) override;
  const common::RobotState& state() const override { return st_; }
  const EstimatorStatus& status() const override { return status_; }
  bool extrapolate(int64_t t_ns, common::RobotState& out) override;

  const Eigen::Matrix3d& rotation() const { return R_; }
  const Eigen::Vector3d& velocity() const { return v_; }          // world
  const Eigen::Vector3d& position() const { return p_; }
  const Eigen::Vector3d& footPosition(int i) const { return d_[static_cast<std::size_t>(i)]; }
  const Eigen::Vector3d& gyroBias() const { return bg_; }         // base axes
  const Eigen::Vector3d& accelBias() const { return ba_; }
  const Matrix& covariance() const { return P_; }
  const EkfSettings& settings() const { return s_; }
  // The last update's linearization (diagnostics: observability analysis, tests): error transition, the accepted
  // measurement rows and their noise variances.
  struct Linearization {
    Matrix Phi = Matrix::Identity();
    // Touchdown re-initialization of a foot (d_i = p + R fk_i): its error rows become J dx (identity otherwise). The error
    // after this step is Reset Phi dx (observability analysis, D-055; not used by the filter itself).
    Matrix Reset = Matrix::Identity();
    MeasMatrix H;
    MeasVector noise;
    int rows = 0;
  };
  const Linearization& linearization() const { return lin_; }
  // Updates in which a stance foot was treated as rolling (D-056), per foot.
  const std::array<long, 2>& rollingTicks() const { return rolling_ticks_; }

  // ---- model functions (public for the derivative tests) ----------------------------------------------------
  // x (+) dx for the nominal state (R, v, p, d_L, d_R, b_g, b_a).
  struct Nominal {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d v = Eigen::Vector3d::Zero(), p = Eigen::Vector3d::Zero();
    std::array<Eigen::Vector3d, 2> d{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
    Eigen::Vector3d bg = Eigen::Vector3d::Zero(), ba = Eigen::Vector3d::Zero();
  };
  static Nominal retract(const Nominal& x, const Vector& dx);
  // One propagation step of the nominal state with IMU inputs (base axes) w_m, f_m over dt.
  static Nominal propagate(const Nominal& x, const Eigen::Vector3d& w_m, const Eigen::Vector3d& f_m, const Eigen::Vector3d& r_imu,
                           double dt);
  // Its error-state transition (first order in dt for the velocity and position blocks).
  static Matrix transition(const Nominal& x, const Eigen::Vector3d& w_m, const Eigen::Vector3d& f_m, const Eigen::Vector3d& r_imu,
                           double dt);
  // Measurement of stance foot i: 9 rows (body position, rest velocity, height, flat sole) and its Jacobian (9 x 21). fk, Rfk:
  // the sole's position and rotation in the base frame from the encoders.
  using FootVector = Eigen::Matrix<double, kFootRows, 1>;
  using FootJacobian = Eigen::Matrix<double, kFootRows, kNx>;
  static FootVector footMeasurement(const Nominal& x, int i, const Eigen::Vector3d& w_m, const Eigen::Vector3d& fk, const Eigen::Matrix3d& Rfk);
  static FootJacobian footJacobian(const Nominal& x, int i, const Eigen::Vector3d& w_m, const Eigen::Vector3d& fk, const Eigen::Matrix3d& Rfk);

 private:
  void kinematics(const common::RobotObservation& obs);
  bool observationValid(const common::RobotObservation& obs) const;
  void reject(const char* why);
  void publish(const common::RobotObservation& obs);
  Nominal nominal() const;
  void setNominal(const Nominal& x);

  const model::RobotModel& robot_;
  EkfSettings s_;
  pinocchio::Data data_;
  Eigen::Matrix3d R_bi_ = Eigen::Matrix3d::Identity();  // IMU frame -> base frame
  Eigen::Vector3d r_imu_ = Eigen::Vector3d::Zero();     // IMU position in the base frame
  Eigen::Matrix3d R_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d v_ = Eigen::Vector3d::Zero(), p_ = Eigen::Vector3d::Zero(), bg_ = Eigen::Vector3d::Zero(),
                  ba_ = Eigen::Vector3d::Zero(), w_ = Eigen::Vector3d::Zero();
  std::array<Eigen::Vector3d, 2> d_{}, fk_{}, vrel_{}, wrel_{};  // wrel_: sole angular velocity relative to the base (base axes)
  std::array<long, 2> rolling_ticks_{{0, 0}};
  Eigen::Vector3d w_m_last_ = Eigen::Vector3d::Zero(), f_m_last_ = Eigen::Vector3d::Zero();  // last accepted IMU sample (base axes)
  std::array<Eigen::Matrix3d, 2> Rfk_{{Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()}};
  Matrix P_ = Matrix::Identity();
  std::array<bool, 2> contact_prev_{{true, true}};
  Eigen::VectorXd q_fk_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> J_;
  common::RobotState st_;
  EstimatorStatus status_;
  std::int64_t last_t_ns_ = 0;
  bool gap_ = false;
  Nominal backup_x_;
  Matrix backup_P_;
  Linearization lin_;
};

}  // namespace hc::estimation
