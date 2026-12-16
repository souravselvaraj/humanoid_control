#include "humanoid_hw/state_receiver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace hc::hw {

std::string describeStateFaults(std::uint32_t mask) {
  static constexpr std::pair<std::uint32_t, const char*> names[] = {
      {kStateCrc, "checksum"},       {kStateNonFinite, "non-finite value"}, {kStateQuaternion, "quaternion norm"}, {kStateModeMachine, "robot revision (mode_machine)"},
      {kStateModePr, "ankle mode (mode_pr)"}, {kStateRepeated, "tick did not advance"}, {kStateJointRange, "joint outside the model range"},
      {kStateMotorFault, "motor fault code"}, {kStateTickJump, "ticks skipped"}, {kStateUnusedSlot, "activity on a motor slot this robot does not have"}};
  std::string out;
  for (const auto& [bit, name] : names)
    if (mask & bit) out += (out.empty() ? "" : ", ") + std::string(name);
  return out.empty() ? "none" : out;
}

StateReceiver::StateReceiver(std::vector<std::string> joints, Eigen::VectorXd q_min, Eigen::VectorXd q_max, StateReceiverSettings settings)
    : joints_(std::move(joints)), slots_(slotsOf(joints_)), q_min_(std::move(q_min)), q_max_(std::move(q_max)), s_(settings) {
  const auto n = static_cast<Eigen::Index>(joints_.size());
  if (q_min_.size() != n || q_max_.size() != n) throw std::invalid_argument("StateReceiver: one range per joint expected");
  for (int i : {13, 14, 20, 21, 27, 28}) unused_.push_back(i);
}

std::uint32_t StateReceiver::receive(const LowStateImage& m, std::int64_t now_ns, common::RobotObservation& obs) {
  std::uint32_t f = 0;
  const auto n = static_cast<Eigen::Index>(slots_.size());
  if (crcOf(m) != m.crc) f |= kStateCrc;
  if (m.mode_machine != s_.mode_machine) f |= kStateModeMachine;
  if (m.mode_pr != 0) f |= kStateModePr;
  double q2 = 0.0;
  bool finite = true;
  for (float x : m.imu.quaternion) {
    q2 += static_cast<double>(x) * static_cast<double>(x);
    finite = finite && std::isfinite(x);
  }
  for (int i = 0; i < 3; ++i) finite = finite && std::isfinite(m.imu.gyroscope[static_cast<std::size_t>(i)]) && std::isfinite(m.imu.accelerometer[static_cast<std::size_t>(i)]);
  for (Eigen::Index j = 0; j < n; ++j) {
    const MotorStateImage& x = m.motor[static_cast<std::size_t>(slots_[static_cast<std::size_t>(j)])];
    finite = finite && std::isfinite(x.q) && std::isfinite(x.dq) && std::isfinite(x.tau_est);
    const double q = static_cast<double>(x.q);
    if (q < q_min_(j) - s_.joint_range_tolerance || q > q_max_(j) + s_.joint_range_tolerance) f |= kStateJointRange;
    if (x.motorstate != 0) f |= kStateMotorFault;
  }
  if (!finite) f |= kStateNonFinite;
  if (!(std::abs(std::sqrt(q2) - 1.0) <= s_.quaternion_tolerance)) f |= kStateQuaternion;
  for (int i : unused_) {
    const MotorStateImage& x = m.motor[static_cast<std::size_t>(i)];
    if (x.q != 0.0f || x.dq != 0.0f) f |= kStateUnusedSlot;
  }
  // Stream timing: every message with a valid checksum counts for it, usable or not.
  if (!(f & kStateCrc)) {
    if (!have_tick_) {
      timing_.first_ns = now_ns;
      timing_.first_tick = m.tick;
      have_tick_ = true;
    } else {
      const std::uint32_t step = m.tick - timing_.last_tick;  // modulo 2^32: a wrap is a normal step
      if (step == 0 || step > 0x80000000u) {
        f |= kStateRepeated;
      } else {
        // The usual step is whatever the stream's own rate is; a jump is more than 1.5 times the mean so far.
        const double mean = static_cast<double>(timing_.last_tick - timing_.first_tick) / std::max(1.0, static_cast<double>(timing_.received - 1));
        if (timing_.received > 50 && static_cast<double>(step) > 1.5 * mean) {
          f |= kStateTickJump;
          timing_.skipped_ticks += static_cast<long>(std::lround(static_cast<double>(step) / mean)) - 1;
        }
      }
      const double dt = 1e-6 * static_cast<double>(now_ns - timing_.last_ns);
      timing_.max_interval_ms = std::max(timing_.max_interval_ms, dt);
    }
    if (!(f & kStateRepeated)) timing_.last_tick = m.tick;
    timing_.last_ns = now_ns;
    ++timing_.received;
    if (timing_.received > 1) {
      const double span = 1e-9 * static_cast<double>(timing_.last_ns - timing_.first_ns);
      timing_.mean_interval_ms = 1e3 * span / static_cast<double>(timing_.received - 1);
      if (span > 0.0) timing_.ticks_per_second = static_cast<double>(timing_.last_tick - timing_.first_tick) / span;
    }
  }
  for (std::size_t b = 0; b < counts_.size(); ++b)
    if (f & (1u << b)) ++counts_[b];
  if (f & kStateRejects) {
    ++timing_.rejected;
    return f;
  }
  if (obs.joints.q.size() != n) obs.joints.resize(static_cast<int>(n));
  for (Eigen::Index j = 0; j < n; ++j) {
    const MotorStateImage& x = m.motor[static_cast<std::size_t>(slots_[static_cast<std::size_t>(j)])];
    obs.joints.q(j) = static_cast<double>(x.q);
    obs.joints.dq(j) = static_cast<double>(x.dq);
    obs.joints.tau(j) = static_cast<double>(x.tau_est);
  }
  const double inv = 1.0 / std::sqrt(q2);
  for (int i = 0; i < 4; ++i) obs.imu.quat_wxyz(i) = inv * static_cast<double>(m.imu.quaternion[static_cast<std::size_t>(i)]);
  for (int i = 0; i < 3; ++i) {
    obs.imu.gyro(i) = static_cast<double>(m.imu.gyroscope[static_cast<std::size_t>(i)]);
    obs.imu.accel(i) = static_cast<double>(m.imu.accelerometer[static_cast<std::size_t>(i)]);
  }
  obs.t_ns = now_ns;
  obs.seq = static_cast<std::uint64_t>(++timing_.used);
  return f;
}

}  // namespace hc::hw
