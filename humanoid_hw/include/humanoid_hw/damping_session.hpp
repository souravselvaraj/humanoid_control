// Stage 2a of commissioning (docs/HARDWARE_COMMISSIONING.md): damping only, robot fully supported, feet free (D-073).
// Pure logic: no DDS, no clock, no allocation per tick. The program is apps/g1_stage2a_damping.cpp.
//
// Here damping is the ACTIVE command, not a fallback: the safe state is silence. Unlike CommandCertifier (where damping
// passes unarmed and on a stale state, because there it replaces a bad command), nothing is sent before the operator
// confirms, nothing after any fault, and nothing after the end. The robot then receives no more commands; what its
// firmware does then is the question of stage 2 and unknown.
//
// State table (each row is checked at every tick of 2 ms, in this order; "ok" = all conditions of `Ready` below hold):
//   phase          | event                                             | next          | sends
//   Waiting        | operator signal                                   | Ended(stopped)| nothing
//   Waiting        | ok has held for settle_s                          | Ready         | nothing
//   Waiting        | not ok after wait_s                               | Ended(refused)| nothing
//   Ready          | operator signal                                   | Ended(stopped)| nothing
//   Ready          | no confirmation within confirm_s                  | Ended(refused)| nothing
//   Ready          | not ok                                            | Ended(refused)| nothing
//   Ready          | operator confirmed (ok)                           | Active        | at once
//   Active         | operator signal (SIGINT, SIGTERM, SIGHUP)         | Ended(stopped)| nothing more
//   Active         | duration reached                                  | Ended(time)   | nothing more
//   Active         | not ok                                            | Ended(aborted)| nothing more
//   Active         | more than max_gap_s since the last command        | Ended(aborted)| nothing more (no catch-up)
//   Active         | otherwise                                         | Active        | one damping command
//   Ended          | anything                                          | Ended         | nothing, ever
// ok = a usable state (checksum, revision, ankle mode, finite, unit quaternion, joints in range, tick advancing) at most
//      max_state_age_s old, and the newest message not refused for another reason than a repeated tick (normal for the
//      robot, D-071); no motor fault code; nothing on the unused slots; at least min_rate usable states per second;
//      nobody else known to write on rt/lowcmd (unknown counts as somebody), no LowCmd message from anybody else seen;
//      the robot's motion controller reported released (unknown counts as not released).
#pragma once

#include "humanoid_hw/wire.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace hc::hw {

// Faults of a command image against pure damping within the configured gains (bit mask; 0: it may be sent).
enum DampingFault : std::uint32_t {
  kDampCrc = 1u << 0,          // checksum does not match
  kDampHeader = 1u << 1,       // mode_machine or mode_pr not the configured ones
  kDampStiffness = 1u << 2,    // kp != 0 on any slot
  kDampTorque = 1u << 3,       // tau != 0 on any slot
  kDampVelocity = 1u << 4,     // dq != 0 on any slot
  kDampGain = 1u << 5,         // kd of a used slot not in (0, its configured value]
  kDampMode = 1u << 6,         // a used slot not in mode 1
  kDampUnusedSlot = 1u << 7,   // an unused slot not all zero
  kDampReserved = 1u << 8,     // padding or reserved fields not zero
  kDampNonFinite = 1u << 9,    // NaN or Inf anywhere
  kDampLate = 1u << 10         // more than 1 ms between the decision to send and the send (the program was held up): not sent
};
std::string describeDampingFaults(std::uint32_t mask);

// Hard upper bound of any damping gain this program accepts [N m s/rad]: the largest Unitree itself uses for this robot when
// passive (unitree_rl_lab 4960b84, deploy/robots/g1_23dof/config/config.yaml, Passive: kd 3 on every joint). Not a
// manufacturer's statement about safety: PENDING Unitree's review.
constexpr float kDampingKdCap = 3.0f;
constexpr double kStage2aMaxDuration = 120.0;  // [s] the longest session the program accepts

struct DampingSettings {
  std::uint8_t mode_machine = kModeMachine23DofRev10;
  std::array<bool, kSlots> used{};
  std::array<float, kSlots> kd{};  // per slot, in (0, kDampingKdCap]
  double duration_s = 30.0;        // in (0, kStage2aMaxDuration]
  double settle_s = 2.0;           // all conditions must hold this long before the operator is asked
  double wait_s = 20.0;            // ... and within this time after the start
  double confirm_s = 120.0;        // the operator's confirmation within this time after Ready
  double max_state_age_s = 0.010;
  double min_rate = 900.0;         // usable states per second (the robot sends 1000)
  double max_gap_s = 0.020;        // longest interval between two commands while active
};
// Reads [stage2a] duration, kd_<joint> = value for every joint (a missing joint is an error); refuses anything out of bounds.
DampingSettings loadDampingSettings(const std::string& path, const std::vector<std::string>& joints);

std::uint32_t dampingFaults(const LowCmdImage& c, const DampingSettings& s);
LowCmdImage dampingImage(const DampingSettings& s);  // the one command of stage 2a, sealed

enum class DampingPhase { Waiting, Ready, Active, Ended };
enum class DampingEnd { None, Refused, Stopped, Time, Aborted };
const char* phaseName(DampingPhase p);
const char* endName(DampingEnd e);

// Everything the session needs to know at a tick.
struct DampingInputs {
  std::int64_t now_ns = 0;
  bool have_state = false;
  std::int64_t state_ns = 0;     // receive time of the newest usable state
  std::uint32_t state_faults = 0;  // StateFault bits of the newest message (rejecting ones and kStateMotorFault, kStateUnusedSlot)
  double usable_rate = 0.0;      // usable states per second over the last second
  int foreign_writers = -1;      // others writing on rt/lowcmd; -1: not known yet
  bool foreign_traffic = false;  // a LowCmd message not ours was received
  int mode_released = -1;        // the robot's motion controller: 1 released, 0 active, -1 unknown
  bool confirmed = false;        // the operator typed the code
  bool signal = false;           // SIGINT, SIGTERM or SIGHUP arrived
};

class DampingSession {
 public:
  explicit DampingSession(DampingSettings s);
  // One tick: returns true if a damping command is to be sent now. Call it every 2 ms.
  bool tick(const DampingInputs& in);
  DampingPhase phase() const { return phase_; }
  DampingEnd end() const { return end_; }
  const char* reason() const { return reason_; }  // why it is not ok, or why it ended ("" while all is well)
  std::int64_t activeSince() const { return active_ns_; }
  const DampingSettings& settings() const { return s_; }
  // The first condition of Ready that does not hold (a static string), or nullptr.
  const char* notOk(const DampingInputs& in) const;

 private:
  void finish(DampingEnd e, const char* why);
  DampingSettings s_;
  DampingPhase phase_ = DampingPhase::Waiting;
  DampingEnd end_ = DampingEnd::None;
  const char* reason_ = "";
  std::int64_t start_ns_ = -1, ok_since_ = -1, ready_ns_ = -1, active_ns_ = -1, last_sent_ = -1;
};

}  // namespace hc::hw
