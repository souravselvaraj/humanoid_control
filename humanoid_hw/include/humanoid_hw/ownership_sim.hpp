// The robot's motion_switcher service and its own controller, SIMULATED (D-073): for g1_dds_plant and the tests only. Library
// humanoid_hw_simulated, which no program that may command the robot links (D-074). Loopback only, in every build.
#pragma once

#include "humanoid_hw/ownership_dds.hpp"

#include <cstdint>
#include <memory>
#include <string>

namespace hc::hw {

// The robot's motion_switcher service, simulated: answers all five APIs of Unitree's client and counts the calls.
class SimulatedMotionSwitcher {
 public:
  SimulatedMotionSwitcher(int domain, const std::string& interface, const std::string& form, const std::string& name);
  ~SimulatedMotionSwitcher();
  SimulatedMotionSwitcher(const SimulatedMotionSwitcher&) = delete;
  SimulatedMotionSwitcher& operator=(const SimulatedMotionSwitcher&) = delete;
  long calls(std::int32_t api_id) const;  // so far
  std::string name() const;
  void setName(const std::string& name);  // tests: the robot's own controller re-enabled (or released) by its operator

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
