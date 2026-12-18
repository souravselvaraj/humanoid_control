// ROBOT BUILD ONLY (CMake HC_ROBOT_NETWORK=ON, library humanoid_hw_robot_link; D-074): the only two functions that make the
// permissions of launch_gate.hpp. Not compiled into any other build.
#include "humanoid_hw/launch_gate.hpp"

#include <stdexcept>

namespace hc::hw {

RobotNetwork openRobotNetwork(const std::string& interface, bool rehearsal, int rehearsal_domain) {
  if (rehearsal) {
    requireSimulationChannel(rehearsal_domain, interface);  // throws: "lo" and a domain other than 0 only
    return RobotNetwork(rehearsal_domain, interface, true);
  }
  if (const char* why = robotInterfaceProblem(interface, listInterfaces())) throw std::invalid_argument("--interface " + interface + ": " + why);
  return RobotNetwork(kRobotDomain, interface, false);
}

RobotLink grantRobotLink(const RobotNetwork& network, const DampingInputs& evidence, double max_state_age_s, double min_rate) {
  if (const char* why = ownershipNotOk(evidence, max_state_age_s, min_rate)) throw std::invalid_argument(std::string("no permission to command: ") + why);
  if (!evidence.confirmed) throw std::invalid_argument("no permission to command: the operator has not confirmed");
  if (evidence.signal) throw std::invalid_argument("no permission to command: stopped by the operator");
  return RobotLink(network);
}

}  // namespace hc::hw
