// From a received LowState to a RobotObservation, with everything that can be wrong about it made explicit (M12).
// Runs on whatever thread delivers messages; hand-over to the control thread is the caller's (a triple buffer).
#pragma once

#include "humanoid_common/types.hpp"
#include "humanoid_hw/wire.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace hc::hw {

// Why a message was not used (bit mask), and conditions that are reported but do not reject it.
enum StateFault : std::uint32_t {
  kStateCrc = 1u << 0,          // checksum mismatch
  kStateNonFinite = 1u << 1,    // NaN or Inf in a used field
  kStateQuaternion = 1u << 2,   // |q| not 1 within the tolerance
  kStateModeMachine = 1u << 3,  // not the expected robot revision
  kStateModePr = 1u << 4,       // ankles not in PR (serial) mode
  kStateRepeated = 1u << 5,     // the tick did not advance: the same or an older message
  kStateJointRange = 1u << 6,   // a joint outside its model range by more than the tolerance: wrong model, map or offset
  kStateRejects = (1u << 7) - 1,
  kStateMotorFault = 1u << 8,   // a used motor reports a fault code
  kStateTickJump = 1u << 9,     // ticks were skipped
  kStateUnusedSlot = 1u << 10   // a slot that does not exist on the 23-DoF robot reports motion: another robot variant
};
std::string describeStateFaults(std::uint32_t mask);

struct StateReceiverSettings {
  std::uint8_t mode_machine = kModeMachine23DofRev10;
  double quaternion_tolerance = 1e-2;  // float quaternion of the IMU
  double joint_range_tolerance = 0.2;  // [rad]
};

// Timing of the stream, from the host's monotonic receive times and the robot's tick. The tick's unit is not documented; its
// rate against the host clock is measured, never assumed. One-way latency cannot be observed from here.
struct StreamTiming {
  long received = 0, used = 0, rejected = 0, skipped_ticks = 0;
  std::int64_t first_ns = 0, last_ns = 0;
  std::uint32_t first_tick = 0, last_tick = 0;
  double mean_interval_ms = 0.0, max_interval_ms = 0.0;
  double ticks_per_second = 0.0;  // since the first message
};

class StateReceiver {
 public:
  // joints: the order of every joint array handed out; q_min, q_max: the model's range in that order.
  StateReceiver(std::vector<std::string> joints, Eigen::VectorXd q_min, Eigen::VectorXd q_max, StateReceiverSettings settings = {});

  // Decodes one message received at host time now_ns (monotonic). Returns the faults; obs is written only if none of them
  // rejects the message. obs.t_ns is the host's receive time, obs.seq counts used messages. Allocation-free once obs is sized.
  std::uint32_t receive(const LowStateImage& s, std::int64_t now_ns, common::RobotObservation& obs);

  const StreamTiming& timing() const { return timing_; }
  const std::vector<std::string>& jointNames() const { return joints_; }
  const std::vector<int>& slots() const { return slots_; }
  // Counters per fault bit, since construction.
  const std::array<long, 16>& faultCounts() const { return counts_; }

 private:
  std::vector<std::string> joints_;
  std::vector<int> slots_;
  std::vector<int> unused_;  // slots that must stay silent on a 23-DoF robot
  Eigen::VectorXd q_min_, q_max_;
  StateReceiverSettings s_;
  StreamTiming timing_;
  std::array<long, 16> counts_{};
  bool have_tick_ = false;
};

}  // namespace hc::hw
