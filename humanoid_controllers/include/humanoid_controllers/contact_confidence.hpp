// Contact confidence for the state estimator, from the controller's contact set (the G1 has no foot force
// sensors, D-030; review finding 6, D-040). Per foot, in [0, 1]:
//   0 while the foot is not in the contact set;
//   after an activation, a linear ramp to 1 over ramp_in (a foot that has just touched down may still be
//   settling or sliding: its kinematic measurement is down-weighted, not trusted at once);
//   before a planned lift-off, scaled by the remaining fraction of the unload window (an unloading foot carries
//   little normal force and may slip).
// The estimator scales a foot's measurement noise by 1 / confidence and ignores it below its min_confidence;
// its innovation gate rejects whatever the kinematics contradict. Real-time safe (fixed-size state).
#pragma once

#include <algorithm>
#include <array>

namespace hc::controllers {

struct ContactConfidence {
  double ramp_in = 0.02;                          // [s]
  std::array<double, 2> value{{1.0, 1.0}};
  std::array<double, 2> active_for{{1e9, 1e9}};   // [s] since activation (initially active: fully confident)
  // dt: time since the previous call; unload_fraction: 1 when not unloading, else (time to lift-off) / unload_time.
  void update(double dt, const std::array<bool, 2>& active, const std::array<double, 2>& unload_fraction) {
    for (std::size_t i = 0; i < 2; ++i) {
      active_for[i] = active[i] ? active_for[i] + dt : 0.0;
      const double ramp = ramp_in > 0.0 ? std::min(1.0, active_for[i] / ramp_in) : 1.0;
      value[i] = active[i] ? ramp * std::clamp(unload_fraction[i], 0.0, 1.0) : 0.0;
    }
  }
};

}  // namespace hc::controllers
