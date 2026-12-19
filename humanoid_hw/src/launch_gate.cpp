#include "humanoid_hw/launch_gate.hpp"

#include "humanoid_hw/state_receiver.hpp"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>

#include <stdexcept>

namespace hc::hw {

void requireSimulationChannel(int domain, const std::string& interface) {
  if (interface != "lo") throw std::invalid_argument("motor commands are limited to the loopback interface \"lo\" (simulation); refused: \"" + interface + "\"");
  if (domain == kRobotDomain) throw std::invalid_argument("DDS domain 0 is the robot's; a simulation uses another one");
}

void requireCommandChannel(int domain, const std::string& interface, const RobotLink* link) {
  if (link == nullptr) return requireSimulationChannel(domain, interface);
  if (domain != link->network().domain() || interface != link->network().interface())
    throw std::invalid_argument("a motor command channel on \"" + interface + "\", domain " + std::to_string(domain) + ": not the network of its permission");
}

void requireQueryChannel(int domain, const std::string& interface, const RobotNetwork* network) {
  if (network == nullptr) return requireSimulationChannel(domain, interface);
  if (domain != network->domain() || interface != network->interface())
    throw std::invalid_argument("a query on \"" + interface + "\", domain " + std::to_string(domain) + ": not the checked network");
}

std::vector<InterfaceInfo> listInterfaces() {
  std::vector<InterfaceInfo> out;
  ifaddrs* list = nullptr;
  if (getifaddrs(&list) != 0) throw std::runtime_error("getifaddrs failed");
  for (const ifaddrs* a = list; a != nullptr; a = a->ifa_next) {
    if (a->ifa_name == nullptr) continue;
    InterfaceInfo* info = nullptr;
    for (InterfaceInfo& i : out)
      if (i.name == a->ifa_name) info = &i;
    if (info == nullptr) {
      out.push_back({a->ifa_name, false, {}});
      info = &out.back();
    }
    info->up = info->up || ((a->ifa_flags & IFF_UP) && (a->ifa_flags & IFF_RUNNING));
    if (a->ifa_addr != nullptr && a->ifa_addr->sa_family == AF_INET)
      info->ipv4.push_back(ntohl(reinterpret_cast<const sockaddr_in*>(a->ifa_addr)->sin_addr.s_addr));
  }
  freeifaddrs(list);
  return out;
}

const char* robotInterfaceProblem(const std::string& interface, const std::vector<InterfaceInfo>& table) {
  if (interface.empty()) return "no interface named";
  if (interface == "lo") return "the loopback interface is not the robot's network";
  for (const InterfaceInfo& i : table) {
    if (i.name != interface) continue;
    if (!i.up) return "the interface is not up";
    for (std::uint32_t a : i.ipv4)
      if ((a & kRobotSubnetMask) == kRobotSubnet) return nullptr;
    return "the interface has no address in 192.168.123.0/24, the robot's network";
  }
  return "no such interface";
}

const char* ownershipNotOk(const DampingInputs& in, double max_state_age_s, double min_rate) {
  if (!in.have_state) return "no usable state";
  // A repeated tick is normal for the robot (every twentieth message, with new data; D-071): not a fault of the newest message.
  // A stream that repeats itself only is caught by the age of the newest usable state below.
  if (in.state_faults & kStateRejects & ~static_cast<std::uint32_t>(kStateRepeated)) return "the newest message is not usable";
  if (in.state_faults & kStateMotorFault) return "a motor reports a fault code";
  if (in.state_faults & kStateUnusedSlot) return "a slot this robot does not have reports motion";
  if (!(static_cast<double>(in.now_ns - in.state_ns) <= 1e9 * max_state_age_s)) return "the newest usable state is too old";
  if (!(in.usable_rate >= min_rate)) return "too few usable states per second";
  if (in.foreign_writers < 0) return "not known yet who else writes on rt/lowcmd";
  if (in.foreign_writers > 0) return "somebody else writes on rt/lowcmd";
  if (in.foreign_traffic) return "LowCmd messages from somebody else arrive";
  if (in.mode_released < 0) return "the robot's motion controller: no answer";
  if (in.mode_released == 0) return "the robot's motion controller is active";
  return nullptr;
}

bool Confirmation::feed(const std::string& line, bool asked) {
  if (lines_.empty()) return false;  // nothing can confirm an empty list
  if (done()) return true;
  if (!asked) return false;  // typed before the question: ignored
  std::string l = line;
  while (!l.empty() && (l.back() == '\r' || l.back() == ' ')) l.pop_back();
  if (l == lines_[next_]) ++next_;
  else next_ = l == lines_[0] ? 1 : 0;  // a wrong line starts over (it may itself be the first one)
  return done();
}

const char* robotRunRefusal(const ControllerRequest& r) {
  if (!r.hardware) return nullptr;
  if (!r.deployment) return "--hardware needs --deployment DIR: a frozen configuration, verified against its manifest";
  if (r.configured) return "--hardware takes no --config, --wbc-config, --mpc-config, --set or --torque-fraction";
  if (r.fault_injection) return "--hardware takes no fault injection (--inject, --kill-at, --stall-at)";
  if (r.robot && r.domain_given) return "--hardware uses the robot's domain 0: no --domain";
  if (r.mpc_cpus) return "--hardware takes no --mpc-cpus (an open experiment, D-073)";
  if (r.robot && !r.supported)
    return "--hardware needs --supported-start: on the robot this controller starts from the posture stage (a released robot hangs limp, never in the standing posture)";
  if (!(r.duration_s > 0.0 && r.duration_s <= kRobotRunMaxDuration)) return "--hardware: --duration must be in (0, 120] s";
  if (!r.terminal) return "--hardware: the confirmation is typed in a terminal, and stdin is not one";
  return nullptr;
}

}  // namespace hc::hw
