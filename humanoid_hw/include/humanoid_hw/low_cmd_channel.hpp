// Motor commands over DDS (M12; Unitree SDK2) - SIMULATION ONLY.
//
// The constructor refuses every network interface but the loopback "lo", and refuses the robot's DDS domain, 0. There is no flag, no
// environment variable and no build option that lifts this: commanding the physical robot is a later, separately authorized
// change (PLAN §13). Every command passes the CommandCertifier; there is no way to publish an uncertified one.
#pragma once

#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/wire.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace hc::hw {

class LowCmdChannel {
 public:
  LowCmdChannel(int domain, const std::string& interface, CommandCertifier& certifier, const std::string& topic = "rt/lowcmd");
  ~LowCmdChannel();
  LowCmdChannel(const LowCmdChannel&) = delete;
  LowCmdChannel& operator=(const LowCmdChannel&) = delete;

  // Seals (checksum), certifies and publishes; what goes out is `cmd` or, on any fault, damping. Returns the certificate.
  // One thread (the certifier's); may allocate and block: never the control thread (DdsRobotIO has a writer thread).
  // certified_ns: when certification was done, before the DDS write (optional, for timing records).
  Certificate send(LowCmdImage& cmd, const CommandStamp& stamp, std::int64_t now_ns, std::int64_t* certified_ns = nullptr);
  long writeFailures() const { return write_failures_; }  // writes DDS refused (the same thread as send)

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  CommandCertifier& certifier_;
  long write_failures_ = 0;
};

// The simulated robot's side of the same two topics, for tests and g1_dds_plant; the same restrictions.
class SimulatedRobotChannel {
 public:
  using CommandHandler = std::function<void(const LowCmdImage&, std::int64_t receive_ns)>;
  SimulatedRobotChannel(int domain, const std::string& interface, CommandHandler handler);
  ~SimulatedRobotChannel();
  SimulatedRobotChannel(const SimulatedRobotChannel&) = delete;
  SimulatedRobotChannel& operator=(const SimulatedRobotChannel&) = delete;
  bool publish(LowStateImage& state);           // seals and sends
  bool publishRaw(const LowStateImage& state);  // as it is, whatever its checksum (fault injection)

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Throws unless (domain, interface) is a simulation-only channel.
void requireSimulationChannel(int domain, const std::string& interface);

}  // namespace hc::hw
