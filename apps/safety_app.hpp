// Safety supervisor in the simulation apps (shared): settings from the [safety] section of the controller
// configuration (defaults: SafetySettings), and the summary line.
#pragma once

#include "humanoid_common/config.hpp"
#include "humanoid_safety/safety_supervisor.hpp"

#include <cstdio>

namespace hc {

inline safety::SafetySettings safetySettings(const common::Config& c) {
  safety::SafetySettings s;
  s.max_tilt = c.getDouble("safety.max_tilt", s.max_tilt);
  s.position_margin = c.getDouble("safety.position_margin", s.position_margin);
  s.velocity_factor = c.getDouble("safety.velocity_factor", s.velocity_factor);
  s.max_observation_age = c.getDouble("safety.max_observation_age", s.max_observation_age);
  s.max_controller_failures = c.getInt("safety.max_controller_failures", s.max_controller_failures);
  s.max_stale_policy = c.getInt("safety.max_stale_policy", s.max_stale_policy);
  s.max_viability_conflict = c.getInt("safety.max_viability_conflict", s.max_viability_conflict);
  s.max_recovery = c.getDouble("safety.max_recovery", s.max_recovery);
  s.max_torque_rate = c.getDouble("safety.max_torque_rate", s.max_torque_rate);
  s.kp_hold = c.getDouble("safety.kp_hold", s.kp_hold);
  s.kd_hold = c.getDouble("safety.kd_hold", s.kd_hold);
  s.hold_feedforward = c.getBool("safety.hold_feedforward", s.hold_feedforward);
  s.kd_damp = c.getDouble("safety.kd_damp", s.kd_damp);
  s.bridge_observation_faults = c.getBool("safety.bridge_observation_faults", s.bridge_observation_faults);
  s.max_observation_gap = c.getDouble("safety.max_observation_gap", s.max_observation_gap);
  s.packet_window = c.getInt("safety.packet_window", s.packet_window);
  s.max_bad_packets = c.getInt("safety.max_bad_packets", s.max_bad_packets);
  s.joint_limit_recovery = c.getBool("safety.joint_limit_recovery", s.joint_limit_recovery);
  s.joint_recovery_time = c.getDouble("safety.joint_recovery_time", s.joint_recovery_time);
  s.joint_recovery_brake_time = c.getDouble("safety.joint_recovery_brake_time", s.joint_recovery_brake_time);
  s.joint_recovery_max_depth = c.getDouble("safety.joint_recovery_max_depth", s.joint_recovery_max_depth);
  s.min_support_fraction = c.getDouble("safety.min_support_fraction", s.min_support_fraction);
  s.min_hold_dcm_inside = c.getDouble("safety.min_hold_dcm_inside", s.min_hold_dcm_inside);
  return s;
}

inline void printSafety(const safety::SafetySupervisor& sup) {
  const auto& s = sup.status();
  std::printf("safety: mode %s (latched faults 0x%x, escalated at %.3f s) | degraded ticks %ld (torque clamped/rate-limited %ld), fallback "
              "ticks %ld, damping ticks %ld\n",
              safety::toString(s.mode), s.latched, s.transition_time, s.degraded_ticks, s.clamped_ticks, s.fallback_ticks, s.damping_ticks);
  if (sup.settings().bridge_observation_faults || s.packets_corrupt + s.packets_repeated + s.packets_out_of_order + s.packets_late > 0)
    std::printf("observation link (D-050, bridging %s, gap bound %.0f ms): packets corrupt %ld, repeated %ld, out of order %ld, late %ld, "
                "future %ld | bridged ticks %ld, longest bridged gap %.1f ms\n",
                sup.settings().bridge_observation_faults ? "on" : "off", 1e3 * sup.settings().max_observation_gap, s.packets_corrupt,
                s.packets_repeated, s.packets_out_of_order, s.packets_late, s.packets_future, s.bridged_ticks, 1e3 * s.max_bridged_gap);
  if (sup.settings().joint_limit_recovery || s.joint_recoveries > 0)
    std::printf("joint-limit recovery (D-051, %s): episodes %ld, ticks %ld, longest %.3f s\n", sup.settings().joint_limit_recovery ? "on" : "off",
                s.joint_recoveries, s.joint_recovery_ticks, s.longest_joint_recovery);
}

}  // namespace hc
