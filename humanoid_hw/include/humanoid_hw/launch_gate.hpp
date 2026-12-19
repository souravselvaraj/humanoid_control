// The launch gate of the programs that may command the robot (D-074). Pure parts, compiled in every build; no SDK, no DDS.
//
// Two permissions, each a type that only one function can make:
//   RobotNetwork  the robot's DDS network, checked BEFORE anything joins it: domain 0 on the named interface, which must be up
//                 and have an IPv4 address in 192.168.123.0/24 (the robot's internal network: Unitree's G1 documentation, and
//                 the read-only sessions of 2026-12-16/17 on 192.168.123.222). It allows only what asks without commanding:
//                 the mode query (ModeQuery: CheckMode, nothing else is registered). Or a REHEARSAL: the loopback interface and
//                 a domain other than 0, against the simulated robot - the same code path as on the robot, so that it can be
//                 tested; only the network differs.
//   RobotLink     permission to send motor commands on that network (LowCmdChannel, DdsRobotIO, DampingSender). Granted only
//                 when the ownership conditions hold (ownershipNotOk() == nullptr) AND the operator has confirmed.
// The two factories, openRobotNetwork and grantRobotLink, are compiled only in the robot build (CMake HC_ROBOT_NETWORK=ON,
// preset `robot`, library humanoid_hw_robot_link). In every other build nothing can make either type, and every transmitting
// class keeps refusing everything but the loopback interface and a domain other than 0, as before D-074.
// This is a boundary for review and for builds, not against malice: code that is changed can do anything. Each factory is
// called in exactly one place per program (g1_stage2a_damping, g1_posture, g1_dds_control).
#pragma once

#include "humanoid_hw/damping_session.hpp"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace hc::hw {

constexpr int kRobotDomain = 0;
constexpr std::uint32_t kRobotSubnet = 0xC0A87B00u, kRobotSubnetMask = 0xFFFFFF00u;  // 192.168.123.0/24

class RobotNetwork {
 public:
  int domain() const { return domain_; }
  const std::string& interface() const { return interface_; }
  bool rehearsal() const { return rehearsal_; }

 private:
  RobotNetwork(int domain, std::string interface, bool rehearsal) : domain_(domain), interface_(std::move(interface)), rehearsal_(rehearsal) {}
  friend RobotNetwork openRobotNetwork(const std::string& interface, bool rehearsal, int rehearsal_domain);
  int domain_;
  std::string interface_;
  bool rehearsal_;
};

class RobotLink {
 public:
  const RobotNetwork& network() const { return network_; }

 private:
  explicit RobotLink(RobotNetwork network) : network_(std::move(network)) {}
  friend RobotLink grantRobotLink(const RobotNetwork& network, const DampingInputs& evidence, double max_state_age_s, double min_rate);
  RobotNetwork network_;
};

// ROBOT BUILD ONLY (robot_link.cpp). Throws std::invalid_argument with the reason:
// - robot: unless robotInterfaceProblem(interface, listInterfaces()) is nullptr; the domain is kRobotDomain.
// - rehearsal: unless the interface is "lo" and rehearsal_domain is not kRobotDomain.
RobotNetwork openRobotNetwork(const std::string& interface, bool rehearsal, int rehearsal_domain);
// ROBOT BUILD ONLY. Throws unless ownershipNotOk(evidence, ...) is nullptr, evidence.confirmed, and no signal arrived.
RobotLink grantRobotLink(const RobotNetwork& network, const DampingInputs& evidence, double max_state_age_s, double min_rate);

// --- pure checks, every build ---

struct InterfaceInfo {
  std::string name;
  bool up = false;
  std::vector<std::uint32_t> ipv4;  // host byte order
};
std::vector<InterfaceInfo> listInterfaces();  // getifaddrs(3): reads only
// nullptr if `interface` exists, is up, is not the loopback and has an address in 192.168.123.0/24; otherwise why not.
const char* robotInterfaceProblem(const std::string& interface, const std::vector<InterfaceInfo>& table);

// Throws unless (domain, interface) is a simulation-only channel: the loopback interface "lo" and a domain other than 0.
void requireSimulationChannel(int domain, const std::string& interface);
// Throws unless (domain, interface) may carry motor commands: a simulation channel (link == nullptr: "lo" and a domain other
// than 0, requireSimulationChannel) or exactly the network of `link`.
void requireCommandChannel(int domain, const std::string& interface, const RobotLink* link);
// The same for what only asks (the mode query): a simulation channel or exactly `network`.
void requireQueryChannel(int domain, const std::string& interface, const RobotNetwork* network);

// The ownership conditions of stage 2a's Ready (damping_session.hpp, the comment there lists them), shared by every program
// that may command: the first that does not hold (a static string), or nullptr.
const char* ownershipNotOk(const DampingInputs& in, double max_state_age_s, double min_rate);

// The operator's confirmation: the expected lines, typed in order once the program has asked. A wrong line starts over.
class Confirmation {
 public:
  explicit Confirmation(std::vector<std::string> lines) : lines_(std::move(lines)) {}
  // One line of the terminal; returns true once every expected line has been typed in order (and stays true).
  bool feed(const std::string& line, bool asked);
  bool done() const { return next_ == lines_.size() && !lines_.empty(); }

 private:
  std::vector<std::string> lines_;
  std::size_t next_ = 0;
};

// What g1_dds_control was asked to do, as far as the robot is concerned; robotRunRefusal says what --hardware forbids.
struct ControllerRequest {
  bool hardware = false;          // --hardware (the robot) or --rehearsal (the same path on loopback)
  bool robot = false;             // --hardware itself
  bool deployment = false;        // --deployment DIR given
  bool configured = false;        // --config, --wbc-config, --mpc-config, --set or --torque-fraction
  bool fault_injection = false;   // --inject, --kill-at, --stall-at
  bool domain_given = false;      // --domain
  bool mpc_cpus = false;          // --mpc-cpus (an open experiment, D-073)
  bool terminal = false;          // stdin is a terminal
  bool supported = false;         // --supported-start (on the robot the only start: a released robot hangs limp, D-075)
  double duration_s = 0.0;
};
constexpr double kRobotRunMaxDuration = 120.0;  // [s] longest run of the controller on the robot (stage 4: 20 s, stage 5: 10 and 60 s)
// nullptr if the request may proceed (always, without --hardware / --rehearsal); otherwise why not.
const char* robotRunRefusal(const ControllerRequest& r);

}  // namespace hc::hw
