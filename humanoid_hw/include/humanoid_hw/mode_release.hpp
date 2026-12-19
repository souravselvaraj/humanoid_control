// The release of the robot's own motion controller (D-075; for the owner's review: run only by the operator, the robot hanging in
// its support, after Developer Mode has stopped that controller's commands). Unitree SDK2's motion_switcher service.
//
// ModeRelease registers exactly two APIs of the service: CheckMode (1001) and ReleaseMode (1003), each sent as Unitree's own
// MotionSwitcherClient sends it (an empty parameter string; read from the compiled SDK, libunitree_sdk2.a 21d0a3b). SelectMode,
// SetSilent and GetSilent are not registered: the SDK refuses them before sending (3103). It contains no motor-command writer.
// It changes the robot's state: loopback only, unless given a RobotNetwork (launch_gate.hpp, robot build only).
#pragma once

#include "humanoid_hw/launch_gate.hpp"
#include "humanoid_hw/ownership_dds.hpp"

#include <cstdint>
#include <memory>
#include <string>

namespace hc::hw {

class ModeRelease {
 public:
  ModeRelease(int domain, const std::string& interface, double timeout_s, const RobotNetwork* network);
  ~ModeRelease();
  ModeRelease(const ModeRelease&) = delete;
  ModeRelease& operator=(const ModeRelease&) = delete;
  ModeAnswer check();
  std::int32_t release();                       // the SDK's code: 0 accepted
  std::int32_t probeOtherApi(std::int32_t api);  // tests: anything else is refused before sending (kSdkApiNotRegistered)

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hc::hw
