// Estimator settings from the [estimation] and [ekf] sections of a configuration (no simulator: also for g1_dds_control).
#pragma once

#include "humanoid_common/config.hpp"
#include "humanoid_estimation/error_state_ekf.hpp"
#include "humanoid_estimation/kinematic_kf.hpp"

namespace hc {

inline estimation::KfSettings kfSettings(const common::Config& c) {
  estimation::KfSettings s;
  s.accel_noise = c.getDouble("estimation.accel_noise", s.accel_noise);
  s.foot_noise_stance = c.getDouble("estimation.foot_noise_stance", s.foot_noise_stance);
  s.foot_noise_swing = c.getDouble("estimation.foot_noise_swing", s.foot_noise_swing);
  s.kin_pos_noise = c.getDouble("estimation.kin_pos_noise", s.kin_pos_noise);
  s.kin_vel_noise = c.getDouble("estimation.kin_vel_noise", s.kin_vel_noise);
  s.height_noise = c.getDouble("estimation.height_noise", s.height_noise);
  return s;
}

// The EKF (D-048): its own [ekf] keys; the kinematic measurement noises are the KF's ([estimation]), so both estimators
// see identical measurement models in comparisons.
inline estimation::EkfSettings ekfSettings(const common::Config& c) {
  estimation::EkfSettings s;
  s.accel_noise = c.getDouble("estimation.accel_noise", s.accel_noise);
  s.foot_noise_stance = c.getDouble("estimation.foot_noise_stance", s.foot_noise_stance);
  s.foot_noise_swing = c.getDouble("estimation.foot_noise_swing", s.foot_noise_swing);
  s.kin_pos_noise = c.getDouble("estimation.kin_pos_noise", s.kin_pos_noise);
  s.kin_vel_noise = c.getDouble("estimation.kin_vel_noise", s.kin_vel_noise);
  s.height_noise = c.getDouble("estimation.height_noise", s.height_noise);
  s.accel_noise = c.getDouble("ekf.accel_noise", s.accel_noise);  // D-060: the EKF's own (the KF keeps [estimation])
  s.gyro_noise = c.getDouble("ekf.gyro_noise", s.gyro_noise);
  s.gyro_bias_walk = c.getDouble("ekf.gyro_bias_walk", s.gyro_bias_walk);
  s.accel_bias_walk = c.getDouble("ekf.accel_bias_walk", s.accel_bias_walk);
  s.init_tilt_std = c.getDouble("ekf.init_tilt_std", s.init_tilt_std);
  s.init_yaw_std = c.getDouble("ekf.init_yaw_std", s.init_yaw_std);
  s.init_gyro_bias_std = c.getDouble("ekf.init_gyro_bias_std", s.init_gyro_bias_std);
  s.init_accel_bias_std = c.getDouble("ekf.init_accel_bias_std", s.init_accel_bias_std);
  s.imu_orientation_noise = c.getDouble("ekf.imu_orientation_noise", s.imu_orientation_noise);
  s.sole_flat_noise = c.getDouble("ekf.sole_flat_noise", s.sole_flat_noise);
  s.imu_yaw_noise = c.getDouble("ekf.imu_yaw_noise", s.imu_yaw_noise);
  s.estimate_yaw_rate_bias = c.getBool("ekf.estimate_yaw_rate_bias", s.estimate_yaw_rate_bias);
  s.gate_chi2 = c.getDouble("ekf.gate_chi2", s.sole_flat_noise > 0.0 ? s.gate_chi2 : 24.32);
  s.foot_noise_stance = c.getDouble("ekf.foot_noise_stance", s.foot_noise_stance);
  s.kin_vel_noise = c.getDouble("ekf.kin_vel_noise", s.kin_vel_noise);
  s.kin_pos_noise = c.getDouble("ekf.kin_pos_noise", s.kin_pos_noise);
  s.roll_rate_threshold = c.getDouble("ekf.roll_rate_threshold", s.roll_rate_threshold);  // D-056 (inf: off)
  s.roll_lever = c.getDouble("ekf.roll_lever", s.roll_lever);
  return s;
}

}  // namespace hc
