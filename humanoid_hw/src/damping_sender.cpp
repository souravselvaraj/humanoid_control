// DampingSender (ownership_dds.hpp) in its own object file (D-075): a program that only listens or asks the mode (the gate's
// monitor, g1_hw_ownership, g1_release_mode) then links no motor-command code at all (checked with nm).
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/ownership_dds.hpp"

#include <algorithm>

namespace hc::hw {

namespace {
CertifierSettings certifierFor(const DampingSettings& s) {
  // The channel's certifier as a second, independent check: every slot's kd capped at the configured one, everything else at
  // zero but what it needs to be valid. Pure damping passes it; nothing else could.
  CertifierSettings c;
  c.mode_machine = s.mode_machine;
  c.damping_kd = 0.0f;
  for (std::size_t i = 0; i < static_cast<std::size_t>(kSlots); ++i)
    if (s.used[i]) {
      c.limits[i] = {true, -100.0f, 100.0f, 1e-6f, 1e-6f, 0.0f, s.kd[i]};
      c.damping_kd = c.damping_kd == 0.0f ? s.kd[i] : std::min(c.damping_kd, s.kd[i]);
    }
  return c;
}
}  // namespace

struct DampingSender::Impl {
  std::unique_ptr<LowCmdChannel> channel;
};
DampingSender::DampingSender(int domain, const std::string& interface, const DampingSettings& settings, const RobotLink* link)
    : s_(settings), certifier_(std::make_unique<CommandCertifier>(certifierFor(settings))), impl_(std::make_unique<Impl>()) {
  impl_->channel = std::make_unique<LowCmdChannel>(domain, interface, *certifier_, "rt/lowcmd", link);  // loopback, or the link's network
}
DampingSender::~DampingSender() { (void)impl_.release(); }
std::uint32_t DampingSender::send(const LowCmdImage& c, std::int64_t decided_ns) {
  const std::uint32_t f = dampingFaults(c, s_) | (monotonicNs() - decided_ns > 1000000 ? kDampLate : 0u);
  if (f != 0) {
    ++refused_;
    return f;
  }
  LowCmdImage out = c;
  impl_->channel->send(out, {static_cast<std::uint64_t>(sent_ + 1), monotonicNs()}, monotonicNs());
  ++sent_;
  return 0;
}
long DampingSender::writeFailures() const { return impl_->channel->writeFailures(); }

}  // namespace hc::hw
