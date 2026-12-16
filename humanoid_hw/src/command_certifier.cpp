#include "humanoid_hw/command_certifier.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace hc::hw {

std::string describeCommandFaults(std::uint32_t mask) {
  static constexpr std::pair<std::uint32_t, const char*> names[] = {
      {kCmdCrc, "checksum"}, {kCmdHeader, "header (mode_machine, mode_pr)"}, {kCmdNonFinite, "non-finite value"}, {kCmdSlot, "motor slot"},
      {kCmdPosition, "position target"}, {kCmdVelocity, "velocity target"}, {kCmdGain, "gain"}, {kCmdFeedforward, "feed-forward torque"},
      {kCmdTorque, "predicted torque"}, {kCmdTorqueStep, "torque step"}, {kCmdStateStale, "state missing or old"}, {kCmdStale, "command old, repeated or late"},
      {kCmdTilt, "base tilt"}, {kCmdNotArmed, "not armed"}, {kCmdReserved, "reserved field not zero"}, {kCmdConflict, "another publisher of commands"}, {kCmdRobotFault, "motor fault code"}};
  std::string out;
  for (const auto& [bit, name] : names)
    if (mask & bit) out += (out.empty() ? "" : ", ") + std::string(name);
  return out.empty() ? "none" : out;
}

CommandCertifier::CommandCertifier(CertifierSettings settings) : s_(std::move(settings)) {
  int used = 0;
  for (const SlotLimits& l : s_.limits) {
    if (!l.used) continue;
    ++used;
    if (!(l.q_min < l.q_max) || !(l.dq_max > 0) || !(l.tau_max > 0) || !(l.kp_max >= 0) || !(l.kd_max > 0) || !std::isfinite(l.tau_max))
      throw std::invalid_argument("CommandCertifier: incomplete limits for a used slot");
    if (s_.damping_kd > l.kd_max) throw std::invalid_argument("CommandCertifier: the damping gain exceeds a slot's kd limit");
  }
  if (used == 0) throw std::invalid_argument("CommandCertifier: no slots");
}

bool CommandCertifier::observe(const LowStateImage& state, std::int64_t receive_ns) {
  if (crcOf(state) != state.crc || state.mode_machine != s_.mode_machine || state.mode_pr != 0) return false;
  double q2 = 0.0;
  for (float x : state.imu.quaternion) q2 += static_cast<double>(x) * static_cast<double>(x);
  if (!(std::abs(q2 - 1.0) < 0.02)) return false;
  for (std::size_t i = 0; i < kSlots; ++i)
    if (s_.limits[i].used && !(std::isfinite(state.motor[i].q) && std::isfinite(state.motor[i].dq))) return false;
  if (have_state_) {
    const std::uint32_t step = state.tick - state_.tick;  // modulo 2^32
    if (step == 0 || (step > 0x80000000u && armed_)) return false;
  }
  robot_fault_ = false;
  for (std::size_t i = 0; i < kSlots; ++i) robot_fault_ = robot_fault_ || (s_.limits[i].used && state.motor[i].motorstate != 0);
  state_ = state;
  state_ns_ = receive_ns;
  have_state_ = true;
  return true;
}

bool CommandCertifier::stateFresh(std::int64_t now_ns) const {
  return have_state_ && now_ns >= state_ns_ && 1e-9 * static_cast<double>(now_ns - state_ns_) <= s_.max_state_age_s;
}

double CommandCertifier::tilt() const {
  // angle between the base z axis and the vertical from the IMU quaternion (w, x, y, z)
  const double w = static_cast<double>(state_.imu.quaternion[0]), x = static_cast<double>(state_.imu.quaternion[1]), y = static_cast<double>(state_.imu.quaternion[2]),
               z = static_cast<double>(state_.imu.quaternion[3]);
  const double n = w * w + x * x + y * y + z * z;
  if (!(n > 0.5)) return 1e9;
  return std::acos(std::clamp((w * w - x * x - y * y + z * z) / n, -1.0, 1.0));
}

LowCmdImage CommandCertifier::dampingCommand() const {
  LowCmdImage c;
  c.mode_pr = 0;
  c.mode_machine = s_.mode_machine;
  for (std::size_t i = 0; i < kSlots; ++i)
    if (s_.limits[i].used) {
      c.motor[i].mode = 1;
      c.motor[i].kd = s_.damping_kd;
    }
  c.crc = crcOf(c);
  return c;
}

bool CommandCertifier::isDamping(const LowCmdImage& c) {
  for (const MotorCmdImage& m : c.motor)
    if (m.kp != 0.0f || m.tau != 0.0f || m.dq != 0.0f || (m.mode != 0 && !(m.kd > 0.0f))) return false;
  return true;
}

std::uint32_t CommandCertifier::check(const LowCmdImage& c, const CommandStamp& stamp, std::int64_t now_ns, Certificate& out) {
  std::uint32_t f = 0;
  auto fault = [&](std::uint32_t bit, int slot) {
    f |= bit;
    if (out.slot < 0) out.slot = slot;
  };
  if (crcOf(c) != c.crc) fault(kCmdCrc, -1);
  if (c.mode_machine != s_.mode_machine || c.mode_pr != 0) fault(kCmdHeader, -1);
  if (c.pad[0] != 0 || c.pad[1] != 0 || c.reserve != std::array<std::uint32_t, 4>{}) fault(kCmdReserved, -1);
  const bool damping = isDamping(c);
  if (!damping && !armed_) fault(kCmdNotArmed, -1);
  if (!damping) {
    if (!stateFresh(now_ns)) fault(kCmdStateStale, -1);
    const bool current = now_ns >= stamp.t_ns && 1e-9 * static_cast<double>(now_ns - stamp.t_ns) <= s_.max_command_age_s;
    const bool follows = !have_last_ || (stamp.seq > last_.seq && stamp.t_ns > last_.t_ns &&
                                         1e-9 * static_cast<double>(stamp.t_ns - last_.t_ns) <= s_.max_command_gap_s);
    if (!current || !follows) fault(kCmdStale, -1);
    if (have_state_ && !(tilt() <= s_.max_tilt_rad)) fault(kCmdTilt, -1);
    if (robot_fault_) fault(kCmdRobotFault, -1);
  }
  for (int i = 0; i < kSlots; ++i) {
    const auto k = static_cast<std::size_t>(i);
    const MotorCmdImage& m = c.motor[k];
    const SlotLimits& l = s_.limits[k];
    if (m.pad[0] != 0 || m.pad[1] != 0 || m.pad[2] != 0 || m.reserve != 0) fault(kCmdReserved, i);
    if (!l.used) {
      if (m.mode != 0 || m.q != 0.0f || m.dq != 0.0f || m.tau != 0.0f || m.kp != 0.0f || m.kd != 0.0f) fault(kCmdSlot, i);
      continue;
    }
    if (m.mode != 1) fault(kCmdSlot, i);
    if (!std::isfinite(m.q) || !std::isfinite(m.dq) || !std::isfinite(m.tau) || !std::isfinite(m.kp) || !std::isfinite(m.kd)) {
      fault(kCmdNonFinite, i);
      continue;
    }
    // Every comparison is "not within", so that an unordered one would fail too.
    if (!(m.kp >= 0.0f && m.kp <= l.kp_max && m.kd >= 0.0f && m.kd <= l.kd_max)) fault(kCmdGain, i);
    if (m.kp > 0.0f && !(m.q >= l.q_min && m.q <= l.q_max)) fault(kCmdPosition, i);
    if (!(std::abs(m.dq) <= l.dq_max)) fault(kCmdVelocity, i);
    if (!(std::abs(m.tau) <= l.tau_max)) fault(kCmdFeedforward, i);
    if (damping || !have_state_) continue;
    const MotorStateImage& x = state_.motor[k];
    const double tau = static_cast<double>(m.tau) + static_cast<double>(m.kp) * (static_cast<double>(m.q) - static_cast<double>(x.q)) +
                       static_cast<double>(m.kd) * (static_cast<double>(m.dq) - static_cast<double>(x.dq));
    const double ratio = std::abs(tau) / static_cast<double>(l.tau_max);
    if (!(ratio <= out.max_torque_ratio)) {
      out.max_torque_ratio = std::isfinite(ratio) ? ratio : 1e9;
      out.torque_slot = i;
    }
    if (!(ratio <= 1.0)) fault(kCmdTorque, i);
    if (have_last_) {
      const double step = std::abs(tau - torque_[k]) / static_cast<double>(l.tau_max);
      if (!(step <= out.max_step_ratio)) {
        out.max_step_ratio = std::isfinite(step) ? step : 1e9;
        out.step_slot = i;
      }
      if (!(step <= s_.max_torque_step)) fault(kCmdTorqueStep, i);
    }
    torque_[k] = tau;
  }
  return f;
}

Certificate CommandCertifier::certify(LowCmdImage& cmd, const CommandStamp& stamp, std::int64_t now_ns) {
  Certificate out;
  out.faults = check(cmd, stamp, now_ns, out);
  out.passed = out.faults == 0;
  if (out.passed) {
    ++certified_;
    // Damping interrupts the sequence: the next command is not compared with one from before it.
    have_last_ = !isDamping(cmd);
    last_ = stamp;
  } else {
    ++rejected_;
    latched_ |= out.faults;
    armed_ = false;
    have_last_ = false;
    cmd = dampingCommand();
  }
  return out;
}

bool CommandCertifier::arm(std::int64_t now_ns) {
  if (!stateFresh(now_ns) || !(tilt() <= s_.max_tilt_rad) || robot_fault_) return false;
  armed_ = true;
  latched_ = 0;
  have_last_ = false;
  return true;
}

}  // namespace hc::hw
