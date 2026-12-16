// Read-only DDS subscription to a G1's rt/lowstate (M12; Unitree SDK2). This library contains no LowCmd code: a program
// that links only humanoid_hw_observer cannot send a motor command. (It is not silent on the network: DDS discovery
// announces the participant, and the SDK's generic channel template carries an unused LowState writer.)
#pragma once

#include "humanoid_hw/wire.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace hc::hw {

// The process's one DDS participant (the SDK keeps it in a singleton): the first call decides; a later call with another
// domain or interface throws.
void joinDds(int domain, const std::string& interface);

class LowStateObserver {
 public:
  // handler runs on the SDK's receive thread, once per message, with the host's monotonic receive time.
  using Handler = std::function<void(const LowStateImage&, std::int64_t receive_ns)>;
  LowStateObserver(int domain, const std::string& interface, Handler handler, const std::string& topic = "rt/lowstate");
  ~LowStateObserver();
  LowStateObserver(const LowStateObserver&) = delete;
  LowStateObserver& operator=(const LowStateObserver&) = delete;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

std::int64_t monotonicNs();

}  // namespace hc::hw
