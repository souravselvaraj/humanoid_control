// Simulator options from the [simulation] section of a configuration (shared by the simulation apps).
#pragma once

#include "humanoid_common/config.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <stdexcept>
#include <string>

namespace hc {

inline sim::SimulatorOptions simulatorOptions(const common::Config& c) {
  sim::SimulatorOptions o;
  o.timestep = c.getDouble("simulation.timestep");
  const std::string integ = c.getString("simulation.integrator");
  o.integrator = integ == "euler" ? mjINT_EULER : integ == "implicitfast" ? mjINT_IMPLICITFAST : integ == "implicit" ? mjINT_IMPLICIT : -1;
  if (o.integrator < 0) throw std::runtime_error("simulation.integrator must be euler, implicitfast or implicit");
  o.friction = c.getDouble("simulation.friction");
  o.joint_damping = c.getDouble("simulation.joint_damping");
  o.joint_friction = c.getDouble("simulation.joint_friction", 0.0);
  o.armature = c.getDouble("simulation.plant_armature");
  o.command_delay = c.getDouble("simulation.command_delay");
  o.observation_delay = c.getDouble("simulation.observation_delay");
  o.noise_q = c.getDouble("simulation.noise_q");
  o.noise_dq = c.getDouble("simulation.noise_dq");
  o.noise_gyro = c.getDouble("simulation.noise_gyro");
  o.noise_accel = c.getDouble("simulation.noise_accel");
  o.noise_orientation = c.getDouble("simulation.noise_orientation");
  o.seed = static_cast<uint64_t>(c.getDouble("simulation.seed"));
  o.noise_seed = static_cast<uint64_t>(c.getDouble("simulation.noise_seed", 0.0));
  o.mass_scale = c.getDouble("simulation.mass_scale", 1.0);
  o.torso_com_dx = c.getDouble("simulation.torso_com_dx", 0.0);
  o.torso_com_dy = c.getDouble("simulation.torso_com_dy", 0.0);
  o.link_mass_noise = c.getDouble("simulation.link_mass_noise", 0.0);
  o.torque_scale = c.getDouble("simulation.torque_scale", 1.0);
  o.bias_q = c.getDouble("simulation.bias_q", 0.0);
  o.bias_gyro = c.getDouble("simulation.bias_gyro", 0.0);
  o.bias_accel = c.getDouble("simulation.bias_accel", 0.0);
  o.bias_orientation = c.getDouble("simulation.bias_orientation", 0.0);
  o.bias_gyro_walk = c.getDouble("simulation.bias_gyro_walk", 0.0);    // D-057 [rad/s/sqrt(s)]
  o.bias_accel_walk = c.getDouble("simulation.bias_accel_walk", 0.0);  // D-057 [m/s^2/sqrt(s)]
  auto vec3 = [&](const char* key) {
    if (!c.has(key)) return Eigen::Vector3d::Zero().eval();
    const Eigen::VectorXd v = c.getVector(key);
    if (v.size() != 3) throw std::runtime_error(std::string(key) + " needs 3 values");
    return Eigen::Vector3d(v).eval();
  };
  o.bias_gyro_offset = vec3("simulation.bias_gyro_offset");
  o.bias_accel_offset = vec3("simulation.bias_accel_offset");
  o.bias_orientation_offset = vec3("simulation.bias_orientation_offset");
  o.imu_rotation_offset = vec3("simulation.imu_rotation_offset");
  o.bias_dq = c.getDouble("simulation.bias_dq", 0.0);
  if (c.has("simulation.bias_q_offset")) o.bias_q_offset = c.getVector("simulation.bias_q_offset");
  o.imu_noise_window = static_cast<int>(c.getDouble("simulation.imu_noise_window", 1.0));
  o.joint_limits = c.getBool("simulation.joint_limits", true);
  // The hoist (D-075): simulation.rope = true; rope_lowering = t0, l0, t1, l1, ... [s, m]; rope_share = s (max tension s m g).
  o.rope = c.getBool("simulation.rope", false);
  if (o.rope) {
    if (c.has("simulation.rope_body")) o.rope_body = c.getString("simulation.rope_body");
    if (c.has("simulation.rope_offset")) o.rope_offset = vec3("simulation.rope_offset");
    o.rope_anchor_height = c.getDouble("simulation.rope_anchor_height", o.rope_anchor_height);
    o.rope_above_com = c.getDouble("simulation.rope_above_com", o.rope_above_com);
    o.rope_k = c.getDouble("simulation.rope_k", o.rope_k);
    o.rope_c = c.getDouble("simulation.rope_c", o.rope_c);
    if (c.has("simulation.rope_max_tension")) o.rope_max_tension = c.getDouble("simulation.rope_max_tension");
    if (c.has("simulation.rope_lowering")) {
      const Eigen::VectorXd v = c.getVector("simulation.rope_lowering");
      if (v.size() % 2 != 0) throw std::runtime_error("simulation.rope_lowering: pairs of time and lowering");
      for (Eigen::Index i = 0; i + 1 < v.size(); i += 2) o.rope_lowering.emplace_back(v(i), v(i + 1));
    }
  }
  return o;
}


}  // namespace hc
