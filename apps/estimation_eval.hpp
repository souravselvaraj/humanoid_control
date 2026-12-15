// Estimator in the simulation loop (shared by the simulation apps): the contact-aided KF fed from the
// simulator's sensor observation (encoders, IMU; noise and delay per [simulation]) and the controller's
// contact set; errors against ground truth for evaluation only (never fed back).
#pragma once

#include "humanoid_common/config.hpp"
#include "humanoid_estimation/error_state_ekf.hpp"
#include "humanoid_estimation/kinematic_kf.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>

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

struct EstimationErrors {
  double max_pos_xy = 0, max_pos_z = 0, max_vel = 0, sum_vel2 = 0, max_ori = 0, max_ang_vel = 0, t_max_vel = 0;
  double max_vel_after = 0, t_after = 1.0;  // velocity error after the initial drop and settling (t > t_after)
  long n = 0;
  void add(const common::RobotState& est, const sim::GroundTruth& gt) {
    const Eigen::Quaterniond qe(est.q(6), est.q(3), est.q(4), est.q(5)), qg(gt.q(6), gt.q(3), gt.q(4), gt.q(5));
    const Eigen::Matrix3d Re = qe.toRotationMatrix(), Rg = qg.toRotationMatrix();
    max_pos_xy = std::max(max_pos_xy, (est.q.head<2>() - gt.q.head<2>()).norm());
    max_pos_z = std::max(max_pos_z, std::abs(est.q(2) - gt.q(2)));
    const double ev = (Re * est.v.head<3>() - Rg * gt.v.head<3>()).norm();  // world linear velocity
    if (ev > max_vel) {
      max_vel = ev;
      t_max_vel = gt.t;
    }
    if (gt.t > t_after) max_vel_after = std::max(max_vel_after, ev);
    sum_vel2 += ev * ev;
    max_ori = std::max(max_ori, Eigen::AngleAxisd(Re.transpose() * Rg).angle());
    max_ang_vel = std::max(max_ang_vel, (est.v.segment<3>(3) - gt.v.segment<3>(3)).norm());
    ++n;
  }
  void print() const {
    std::printf("estimation (vs ground truth): base position drift max xy %.4f m, z %.4f m | world velocity error max %.3f m/s (at t = %.3f "
                "s; after %.1f s: %.3f), RMS %.3f m/s | orientation max %.4f rad | angular velocity max %.3f rad/s\n",
                max_pos_xy, max_pos_z, max_vel, t_max_vel, t_after, max_vel_after, n ? std::sqrt(sum_vel2 / static_cast<double>(n)) : 0.0,
                max_ori, max_ang_vel);
  }
};

}  // namespace hc
