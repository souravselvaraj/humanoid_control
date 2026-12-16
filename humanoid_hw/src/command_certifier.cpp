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
      {kCmdTorque, "predicted torque"}, {kCmdTorqueStep, "torque step"}, {kCmdStateStale, "state missing or old"}, {kCmdSequence, "command timing"},
      {kCmdTilt, "base tilt"}, {kCmdNotArmed, "not armed"}};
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

void CommandCertifier::observe(const LowStateImage& state, std::int64_t now_ns) {
  if (crcOf(state) != state.crc) return;  // not a state: the age check will notice
  state_ = state;
  state_ns_ = now_ns;
  have_state_ = true;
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
    if (m.kp != 0.0f || m.tau != 0.0f || m.dq != 0.0f) return false;
  return true;
}

std::uint32_t CommandCertifier::check(const LowCmdImage& c, std::int64_t now_ns, Certificate& out) {
  std::uint32_t f = 0;
  auto fault = [&](std::uint32_t bit, int slot) {
    f |= bit;
    if (out.slot < 0) out.slot = slot;
  };
  if (crcOf(c) != c.crc) fault(kCmdCrc, -1);
  if (c.mode_machine != s_.mode_machine || c.mode_pr != 0) fault(kCmdHeader, -1);
  const bool damping = isDamping(c);
  if (!damping && !armed_) fault(kCmdNotArmed, -1);
  const bool fresh = have_state_ && now_ns >= state_ns_ && 1e-9 * static_cast<double>(now_ns - state_ns_) <= s_.max_state_age_s;
  if (!damping) {
    if (!fresh) fault(kCmdStateStale, -1);
    if (command_ns_ != 0 && (now_ns <= command_ns_ || 1e-9 * static_cast<double>(now_ns - command_ns_) > s_.max_command_gap_s)) fault(kCmdSequence, -1);
    if (have_state_ && !(tilt() <= s_.max_tilt_rad)) fault(kCmdTilt, -1);
  }
  for (int i = 0; i < kSlots; ++i) {
    const auto k = static_cast<std::size_t>(i);
    const MotorCmdImage& m = c.motor[k];
    const SlotLimits& l = s_.limits[k];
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
    out.max_torque_ratio = std::isfinite(ratio) ? std::max(out.max_torque_ratio, ratio) : 1e9;
    if (!(ratio <= 1.0)) fault(kCmdTorque, i);
    if (have_torque_ && !(std::abs(tau - torque_[k]) <= s_.max_torque_step * static_cast<double>(l.tau_max))) fault(kCmdTorqueStep, i);
    torque_[k] = tau;
  }
  have_torque_ = !damping && have_state_;
  return f;
}

Certificate CommandCertifier::certify(LowCmdImage& cmd, std::int64_t now_ns) {
  Certificate out;
  out.faults = check(cmd, now_ns, out);
  out.passed = out.faults == 0;
  if (out.passed) {
    ++certified_;
  } else {
    ++rejected_;
    latched_ |= out.faults;
    armed_ = false;
    have_torque_ = false;
    cmd = dampingCommand();
  }
  command_ns_ = now_ns;
  return out;
}

bool CommandCertifier::arm(std::int64_t now_ns) {
  const bool fresh = have_state_ && now_ns >= state_ns_ && 1e-9 * static_cast<double>(now_ns - state_ns_) <= s_.max_state_age_s;
  if (!fresh || state_.mode_machine != s_.mode_machine || !(tilt() <= s_.max_tilt_rad)) return false;
  armed_ = true;
  latched_ = 0;
  have_torque_ = false;
  return true;
}

}  // namespace hc::hw
