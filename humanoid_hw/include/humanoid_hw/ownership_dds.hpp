// Who controls the motors: DDS parts of the ownership diagnostic and of stage 2a (M12, D-073; Unitree SDK2).
//
// - ModeQuery asks the robot's motion_switcher service which motion controller is active (Unitree's MotionSwitcherClient::
//   CheckMode, API 1001). It registers that one API and no other: the SDK refuses every other call before sending anything
//   (UT_ROBOT_ERR_CLIENT_API_NOT_REG, 3103), so this code cannot release or select a controller. It does transmit a request,
//   so it is limited to the loopback interface like every other transmitting part; its first use on the robot is a separate
//   authorization (docs/HARDWARE_COMMISSIONING.md).
// - LowCmdListener counts LowCmd messages on rt/lowcmd: whether commands from anybody actually arrive, beside PublisherWatch's
//   question who could send them. Listening only.
// - DampingSender sends one kind of message: pure damping within the configured gains (dampingFaults() == 0). Anything else
//   is refused and not sent. Loopback only (LowCmdChannel).
// - SimulatedMotionSwitcher and ForeignCommandPublisher stand in for the robot's motion_switcher service and its own controller
//   in the simulated robot and the tests. Loopback only.
#pragma once

#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/damping_session.hpp"
#include "humanoid_hw/wire.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace hc::hw {

constexpr std::int32_t kModeApiCheck = 1001, kModeApiSelect = 1002, kModeApiRelease = 1003, kModeApiSetSilent = 1004, kModeApiGetSilent = 1005;
constexpr std::int32_t kSdkApiNotRegistered = 3103;

struct ModeAnswer {
  std::int32_t code = -1;  // 0: answered; otherwise the SDK's error (3104: timeout)
  std::string form, name;  // as reported; an empty name means no motion controller is active (Unitree's examples)
  int released() const { return code != 0 ? -1 : name.empty() ? 1 : 0; }  // 1 released, 0 active, -1 unknown
};

class ModeQuery {
 public:
  ModeQuery(int domain, const std::string& interface, double timeout_s = 2.0);
  ~ModeQuery();
  ModeQuery(const ModeQuery&) = delete;
  ModeQuery& operator=(const ModeQuery&) = delete;
  ModeAnswer check();
  // For the test that proves the point above: the SDK's answer to a call of another API through this client (it must be
  // kSdkApiNotRegistered, and nothing reaches the service).
  std::int32_t probeOtherApi(std::int32_t api_id);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class LowCmdListener {
 public:
  using Handler = std::function<void(const LowCmdImage&, std::int64_t receive_ns)>;  // on the SDK's thread
  LowCmdListener(int domain, const std::string& interface, Handler handler = {});
  ~LowCmdListener();
  LowCmdListener(const LowCmdListener&) = delete;
  LowCmdListener& operator=(const LowCmdListener&) = delete;
  long received() const;
  std::int64_t lastNs() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class DampingSender {
 public:
  DampingSender(int domain, const std::string& interface, const DampingSettings& settings);
  ~DampingSender();
  DampingSender(const DampingSender&) = delete;
  DampingSender& operator=(const DampingSender&) = delete;
  // Sends `c` if dampingFaults(c) == 0 and returns 0; otherwise sends nothing and returns the faults. decided_ns: when the caller
  // decided to send (its session's tick); more than 1 ms ago and nothing is sent (kDampLate). What remains between this check and
  // the wire is the DDS write itself.
  std::uint32_t send(const LowCmdImage& c, std::int64_t decided_ns);
  long sent() const { return sent_; }
  long refused() const { return refused_; }
  long writeFailures() const;

 private:
  DampingSettings s_;
  std::unique_ptr<CommandCertifier> certifier_;
  struct Impl;
  std::unique_ptr<Impl> impl_;
  long sent_ = 0, refused_ = 0;
};

// The robot's motion_switcher service, simulated: answers all five APIs of Unitree's client and counts the calls.
class SimulatedMotionSwitcher {
 public:
  SimulatedMotionSwitcher(int domain, const std::string& interface, const std::string& form, const std::string& name);
  ~SimulatedMotionSwitcher();
  SimulatedMotionSwitcher(const SimulatedMotionSwitcher&) = delete;
  SimulatedMotionSwitcher& operator=(const SimulatedMotionSwitcher&) = delete;
  long calls(std::int32_t api_id) const;  // so far
  std::string name() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// The robot's own controller, simulated: a second writer on rt/lowcmd. Its messages carry kForeignMarker in reserve[3], so that
// the simulated robot can tell them from the ones under test (a real controller's do not).
constexpr std::uint32_t kForeignMarker = 0x0E1F0E1Fu;
class ForeignCommandPublisher {
 public:
  ForeignCommandPublisher(int domain, const std::string& interface);
  ~ForeignCommandPublisher();
  ForeignCommandPublisher(const ForeignCommandPublisher&) = delete;
  ForeignCommandPublisher& operator=(const ForeignCommandPublisher&) = delete;
  bool publish(LowCmdImage c);  // marks and seals it

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hc::hw
