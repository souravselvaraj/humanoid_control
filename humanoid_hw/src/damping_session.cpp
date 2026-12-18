#include "humanoid_hw/damping_session.hpp"

#include "humanoid_common/config.hpp"
#include "humanoid_hw/state_receiver.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace hc::hw {

std::string describeDampingFaults(std::uint32_t mask) {
  static constexpr std::pair<std::uint32_t, const char*> names[] = {
      {kDampCrc, "checksum"},           {kDampHeader, "header (mode_machine, mode_pr)"}, {kDampStiffness, "kp not zero"},
      {kDampTorque, "tau not zero"},    {kDampVelocity, "dq not zero"},                  {kDampGain, "kd outside (0, configured]"},
      {kDampMode, "motor mode not 1"},  {kDampUnusedSlot, "unused slot not zero"},       {kDampReserved, "reserved field not zero"},
      {kDampNonFinite, "non-finite value"}, {kDampLate, "late: decided more than 1 ms before"}};
  std::string out;
  for (const auto& [bit, name] : names)
    if (mask & bit) out += (out.empty() ? "" : ", ") + std::string(name);
  return out.empty() ? "none" : out;
}

DampingSettings loadDampingSettings(const std::string& path, const std::vector<std::string>& joints) {
  const common::Config c = common::Config::fromFile(path);
  DampingSettings s;
  s.duration_s = c.getDouble("stage2a.duration");
  s.confirm_s = c.getDouble("stage2a.confirm_within", s.confirm_s);
  if (!(s.confirm_s > 0.0 && s.confirm_s <= 120.0)) throw std::invalid_argument("stage2a.confirm_within must be in (0, 120] s");
  if (!(s.duration_s > 0.0 && s.duration_s <= kStage2aMaxDuration)) throw std::invalid_argument("stage2a.duration must be in (0, 120] s");
  for (const std::string& j : joints) {
    const int slot = slotOf(j);
    const double kd = c.getDouble("stage2a.kd_" + j);  // every joint explicitly: no default gain
    if (!(kd > 0.0 && kd <= static_cast<double>(kDampingKdCap)))
      throw std::invalid_argument("stage2a.kd_" + j + " must be in (0, " + std::to_string(kDampingKdCap) + "] N m s/rad");
    s.used[static_cast<std::size_t>(slot)] = true;
    s.kd[static_cast<std::size_t>(slot)] = static_cast<float>(kd);
  }
  return s;
}

std::uint32_t dampingFaults(const LowCmdImage& c, const DampingSettings& s) {
  std::uint32_t f = 0;
  if (crcOf(c) != c.crc) f |= kDampCrc;
  if (c.mode_machine != s.mode_machine || c.mode_pr != 0) f |= kDampHeader;
  if (c.pad[0] != 0 || c.pad[1] != 0 || c.reserve != std::array<std::uint32_t, 4>{}) f |= kDampReserved;
  for (std::size_t i = 0; i < static_cast<std::size_t>(kSlots); ++i) {
    const MotorCmdImage& m = c.motor[i];
    if (!std::isfinite(m.q) || !std::isfinite(m.dq) || !std::isfinite(m.tau) || !std::isfinite(m.kp) || !std::isfinite(m.kd)) f |= kDampNonFinite;
    if (m.pad[0] != 0 || m.pad[1] != 0 || m.pad[2] != 0 || m.reserve != 0) f |= kDampReserved;
    if (!s.used[i]) {
      if (m.mode != 0 || m.q != 0.0f || m.dq != 0.0f || m.tau != 0.0f || m.kp != 0.0f || m.kd != 0.0f) f |= kDampUnusedSlot;
      continue;
    }
    if (m.mode != 1) f |= kDampMode;
    if (m.kp != 0.0f) f |= kDampStiffness;
    if (m.tau != 0.0f) f |= kDampTorque;
    if (m.dq != 0.0f) f |= kDampVelocity;
    if (!(m.kd > 0.0f && m.kd <= s.kd[i])) f |= kDampGain;
  }
  return f;
}

LowCmdImage dampingImage(const DampingSettings& s) {
  LowCmdImage c;
  c.mode_machine = s.mode_machine;
  c.mode_pr = 0;
  for (std::size_t i = 0; i < static_cast<std::size_t>(kSlots); ++i)
    if (s.used[i]) {
      c.motor[i].mode = 1;
      c.motor[i].kd = s.kd[i];  // q unused (kp = 0), dq = 0, tau = 0
    }
  c.crc = crcOf(c);
  return c;
}

const char* phaseName(DampingPhase p) {
  switch (p) {
    case DampingPhase::Waiting: return "waiting";
    case DampingPhase::Ready: return "ready";
    case DampingPhase::Active: return "active";
    case DampingPhase::Ended: return "ended";
  }
  return "?";
}
const char* endName(DampingEnd e) {
  switch (e) {
    case DampingEnd::None: return "none";
    case DampingEnd::Refused: return "refused";
    case DampingEnd::Stopped: return "stopped by the operator";
    case DampingEnd::Time: return "time is up";
    case DampingEnd::Aborted: return "aborted";
  }
  return "?";
}

DampingSession::DampingSession(DampingSettings s) : s_(std::move(s)) {
  int used = 0;
  for (std::size_t i = 0; i < static_cast<std::size_t>(kSlots); ++i)
    if (s_.used[i]) {
      ++used;
      if (!(s_.kd[i] > 0.0f && s_.kd[i] <= kDampingKdCap)) throw std::invalid_argument("DampingSession: kd out of (0, cap]");
    }
  if (used == 0) throw std::invalid_argument("DampingSession: no slots");
  if (!(s_.duration_s > 0.0 && s_.duration_s <= kStage2aMaxDuration)) throw std::invalid_argument("DampingSession: duration out of bounds");
}

const char* DampingSession::notOk(const DampingInputs& in) const {
  if (!in.have_state) return "no usable state";
  // A repeated tick is normal for the robot (every twentieth message, with new data; D-071): not a fault of the newest message.
  // A stream that repeats itself only is caught by the age of the newest usable state below.
  if (in.state_faults & kStateRejects & ~static_cast<std::uint32_t>(kStateRepeated)) return "the newest message is not usable";
  if (in.state_faults & kStateMotorFault) return "a motor reports a fault code";
  if (in.state_faults & kStateUnusedSlot) return "a slot this robot does not have reports motion";
  if (!(static_cast<double>(in.now_ns - in.state_ns) <= 1e9 * s_.max_state_age_s)) return "the newest usable state is too old";
  if (!(in.usable_rate >= s_.min_rate)) return "too few usable states per second";
  if (in.foreign_writers < 0) return "not known yet who else writes on rt/lowcmd";
  if (in.foreign_writers > 0) return "somebody else writes on rt/lowcmd";
  if (in.foreign_traffic) return "LowCmd messages from somebody else arrive";
  if (in.mode_released < 0) return "the robot's motion controller: no answer";
  if (in.mode_released == 0) return "the robot's motion controller is active";
  return nullptr;
}

void DampingSession::finish(DampingEnd e, const char* why) {
  phase_ = DampingPhase::Ended;
  end_ = e;
  reason_ = why;
}

bool DampingSession::tick(const DampingInputs& in) {
  if (phase_ == DampingPhase::Ended) return false;
  if (start_ns_ < 0) start_ns_ = in.now_ns;
  const char* bad = notOk(in);
  switch (phase_) {
    case DampingPhase::Waiting:
      if (in.signal) return finish(DampingEnd::Stopped, "signal before confirmation"), false;
      reason_ = bad ? bad : "";
      if (bad) {
        ok_since_ = -1;
        if (static_cast<double>(in.now_ns - start_ns_) > 1e9 * s_.wait_s) finish(DampingEnd::Refused, bad);
        return false;
      }
      if (ok_since_ < 0) ok_since_ = in.now_ns;
      if (static_cast<double>(in.now_ns - ok_since_) >= 1e9 * s_.settle_s) phase_ = DampingPhase::Ready, ready_ns_ = in.now_ns;
      return false;
    case DampingPhase::Ready:
      if (in.signal) return finish(DampingEnd::Stopped, "signal before confirmation"), false;
      if (bad) return finish(DampingEnd::Refused, bad), false;
      if (!in.confirmed && static_cast<double>(in.now_ns - ready_ns_) > 1e9 * s_.confirm_s) return finish(DampingEnd::Refused, "no confirmation"), false;
      if (in.confirmed) {
        phase_ = DampingPhase::Active;
        active_ns_ = in.now_ns;
        last_sent_ = in.now_ns;
        return true;
      }
      return false;
    case DampingPhase::Active:
      if (in.signal) return finish(DampingEnd::Stopped, "signal"), false;
      if (static_cast<double>(in.now_ns - active_ns_) >= 1e9 * s_.duration_s) return finish(DampingEnd::Time, "duration reached"), false;
      if (bad) return finish(DampingEnd::Aborted, bad), false;
      if (static_cast<double>(in.now_ns - last_sent_) > 1e9 * s_.max_gap_s) return finish(DampingEnd::Aborted, "this program was late: no catch-up"), false;
      last_sent_ = in.now_ns;
      return true;
    case DampingPhase::Ended:
      return false;
  }
  return false;
}

}  // namespace hc::hw
