// Independent certification of motor commands (M12): the last check before bytes leave the computer.
//
// It reads the packed LowCmd image, not the controller's data, and predicts each motor's torque from that image and the last
// measured state. It shares no code with the controllers or with humanoid_safety and does not know why a command was issued;
// a mistake in packing, in the slot map, in a unit or in the supervisor is meant to be caught here. What fails is never
// repaired: the command is replaced by damping, and the certifier stays there until it is re-armed explicitly.
//
// Not thread-safe: observe(), certify() and arm() belong to one thread, the one that publishes (DdsRobotIO's writer).
#pragma once

#include "humanoid_hw/wire.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace hc::hw {

enum CommandFault : std::uint32_t {
  kCmdCrc = 1u << 0,           // the checksum does not match the image
  kCmdHeader = 1u << 1,        // wrong mode_machine or ankle mode
  kCmdNonFinite = 1u << 2,
  kCmdSlot = 1u << 3,          // a slot this robot does not have is not all zero, or an existing one has another mode than 1
  kCmdPosition = 1u << 4,      // q target outside the joint's range (only where kp > 0)
  kCmdVelocity = 1u << 5,      // |dq target| above the limit
  kCmdGain = 1u << 6,          // kp or kd negative or above the envelope
  kCmdFeedforward = 1u << 7,   // |tau_ff| above the envelope
  kCmdTorque = 1u << 8,        // predicted motor torque tau + kp (q* - q) + kd (dq* - dq) above the envelope
  kCmdTorqueStep = 1u << 9,    // ... changes by more than the envelope allows between two commands
  kCmdStateStale = 1u << 10,   // no acceptable measured state whose tick advanced recently (missing, frozen, or refused)
  kCmdStale = 1u << 11,        // the command itself is old, from the future, repeated, or too long after the previous one
  kCmdTilt = 1u << 12,         // the measured base tilt is beyond the limit
  kCmdNotArmed = 1u << 13,     // anything but damping requested while not armed
  kCmdRobotFault = 1u << 16,   // a motor of the robot reports a fault code (LowState.motorstate, meaning undocumented)
  kCmdConflict = 1u << 15,     // another publisher on the command topic (raised by the owner of the certifier, see disarm)
  kCmdReserved = 1u << 14      // a padding or reserved field is not zero (padding is not transmitted: the checksum would not match)
};
std::string describeCommandFaults(std::uint32_t mask);

// Per motor slot that exists on the robot. Torque envelopes are a fraction of the model's effort limits: the robot's own
// limits (ankles in PR mode in particular) are not known to this project.
struct SlotLimits {
  bool used = false;
  float q_min = 0, q_max = 0, dq_max = 0, tau_max = 0, kp_max = 0, kd_max = 0;
};
struct CertifierSettings {
  std::uint8_t mode_machine = kModeMachine23DofRev10;
  std::array<SlotLimits, kSlots> limits{};
  double max_state_age_s = 0.010;
  double max_command_age_s = 0.010;  // between the controller computing a command and its certification
  double max_command_gap_s = 0.020;  // between the computation times of consecutive commands
  double max_tilt_rad = 0.5;
  // Largest change of a predicted torque between consecutive commands, as a fraction of tau_max.
  double max_torque_step = 0.5;
  float damping_kd = 2.0f;  // the replacement command: q* unused, dq* = 0, kp = 0, tau = 0
};

// When and as which command the controller computed this one (host monotonic time; seq strictly increasing). Re-sending an
// old command is therefore caught however regularly it is sent: the watchdog for a dead or blocked control thread.
struct CommandStamp {
  std::uint64_t seq = 0;
  std::int64_t t_ns = 0;
};

struct Certificate {
  bool passed = false;        // the requested command goes out unchanged
  std::uint32_t faults = 0;   // of this command
  int slot = -1;              // the first slot at fault
  double max_torque_ratio = 0.0;  // predicted |torque| / tau_max over the slots
  double max_step_ratio = 0.0;    // largest change of a predicted torque since the previous command / tau_max
  int torque_slot = -1, step_slot = -1;  // where these two are
};

class CommandCertifier {
 public:
  explicit CommandCertifier(CertifierSettings settings);

  // The measured state the torque prediction and the age check use; receive_ns: host monotonic time. Only a state that is
  // acceptable (checksum, robot revision, ankle mode, finite values, unit quaternion) and whose tick advanced renews the
  // age: a stream that repeats one message ages like one that stopped. While disarmed, a tick that went back (the robot
  // restarted) starts a new stream. Returns whether the state was taken.
  bool observe(const LowStateImage& state, std::int64_t receive_ns);
  // Certifies `cmd` in place: on a fault it becomes the damping command (with a valid checksum) and the certifier disarms.
  Certificate certify(LowCmdImage& cmd, const CommandStamp& stamp, std::int64_t now_ns);

  // Operator actions. Arming needs a fresh, upright state; it clears the latched faults.
  bool arm(std::int64_t now_ns);
  void disarm(std::uint32_t reason = 0) {  // reason: latched fault bits
    armed_ = false;
    latched_ |= reason;
  }
  bool armed() const { return armed_; }
  std::uint32_t latchedFaults() const { return latched_; }
  long rejected() const { return rejected_; }
  long certified() const { return certified_; }

  LowCmdImage dampingCommand() const;
  // Damping, the one command that is always allowed: kp = 0, tau = 0, dq* = 0 on every slot, and kd > 0 on every enabled
  // one. All zeros is not damping: it lets the robot collapse undamped.
  static bool isDamping(const LowCmdImage& c);

 private:
  std::uint32_t check(const LowCmdImage& c, const CommandStamp& stamp, std::int64_t now_ns, Certificate& out);
  bool stateFresh(std::int64_t now_ns) const;
  double tilt() const;

  CertifierSettings s_;
  LowStateImage state_;
  std::int64_t state_ns_ = 0;
  CommandStamp last_;  // of the previous certified non-damping command since arming
  bool have_state_ = false, have_last_ = false, armed_ = false, robot_fault_ = false;
  std::array<double, kSlots> torque_{};
  std::uint32_t latched_ = 0;
  long rejected_ = 0, certified_ = 0;
};

}  // namespace hc::hw
