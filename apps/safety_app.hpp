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
  s.kd_damp = c.getDouble("safety.kd_damp", s.kd_damp);
  return s;
}

inline void printSafety(const safety::SafetySupervisor& sup) {
  const auto& s = sup.status();
  std::printf("safety: mode %s (latched faults 0x%x, escalated at %.3f s) | degraded ticks %ld (torque clamped/rate-limited %ld), fallback "
              "ticks %ld, damping ticks %ld\n",
              safety::toString(s.mode), s.latched, s.transition_time, s.degraded_ticks, s.clamped_ticks, s.fallback_ticks, s.damping_ticks);
}

}  // namespace hc
