// Who controls the motors: DDS parts of the ownership diagnostic and of stage 2a (M12, D-073; Unitree SDK2).
//
// - ModeQuery asks the robot's motion_switcher service which motion controller is active (Unitree's MotionSwitcherClient::
//   CheckMode, API 1001). It registers that one API and no other: the SDK refuses every other call before sending anything
//   (UT_ROBOT_ERR_CLIENT_API_NOT_REG, 3103), so this code cannot release or select a controller. It does transmit a request:
//   loopback only, unless given a RobotNetwork (launch_gate.hpp, robot build only, D-074).
// - LowCmdListener counts LowCmd messages on rt/lowcmd: whether commands from anybody actually arrive, beside PublisherWatch's
//   question who could send them. Listening only.
// - DampingSender sends one kind of message: pure damping within the configured gains (dampingFaults() == 0). Anything else
//   is refused and not sent. Loopback only, unless given a RobotLink (LowCmdChannel, launch_gate.hpp).
// The simulated motion_switcher service and foreign controller are in ownership_sim.hpp (another library).
#pragma once

#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/damping_session.hpp"
#include "humanoid_hw/launch_gate.hpp"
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
  ModeQuery(int domain, const std::string& interface, double timeout_s = 2.0, const RobotNetwork* network = nullptr);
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
  DampingSender(int domain, const std::string& interface, const DampingSettings& settings, const RobotLink* link = nullptr);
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

}  // namespace hc::hw
