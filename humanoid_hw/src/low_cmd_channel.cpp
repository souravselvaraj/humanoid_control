#include "humanoid_hw/low_cmd_channel.hpp"

#include "humanoid_hw/low_state_observer.hpp"
#include "sdk2_command.hpp"
#include "sdk2_state.hpp"

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include <mutex>
#include <stdexcept>
#include <utility>

namespace hc::hw {

void requireSimulationChannel(int domain, const std::string& interface) {
  if (interface != "lo") throw std::invalid_argument("motor commands are limited to the loopback interface \"lo\" (simulation); refused: \"" + interface + "\"");
  if (domain == 0) throw std::invalid_argument("DDS domain 0 is the robot's; a simulation uses another one");
}

struct LowCmdChannel::Impl {
  SdkLowCmd message;
  std::unique_ptr<unitree::robot::ChannelPublisher<SdkLowCmd>> publisher;
};
LowCmdChannel::LowCmdChannel(int domain, const std::string& interface, CommandCertifier& certifier, const std::string& topic)
    : impl_(std::make_unique<Impl>()), certifier_(certifier) {
  requireSimulationChannel(domain, interface);
  joinDds(domain, interface);
  impl_->publisher = std::make_unique<unitree::robot::ChannelPublisher<SdkLowCmd>>(topic);
  impl_->publisher->InitChannel();
}
// DDS entities are never closed while the process lives (see LowStateObserver's destructor).
LowCmdChannel::~LowCmdChannel() { (void)impl_.release(); }
Certificate LowCmdChannel::send(LowCmdImage& cmd, const CommandStamp& stamp, std::int64_t now_ns, std::int64_t* certified_ns) {
  cmd.crc = crcOf(cmd);
  const Certificate c = certifier_.certify(cmd, stamp, now_ns);
  if (certified_ns != nullptr) *certified_ns = monotonicNs();
  toSdk(cmd, impl_->message);
  if (!impl_->publisher->Write(impl_->message)) ++write_failures_;
  return c;
}

struct SimulatedRobotChannel::Impl {
  std::mutex mutex;
  bool closed = false;
  CommandHandler handler;
  LowCmdImage command;
  SdkLowState message;
  std::unique_ptr<unitree::robot::ChannelPublisher<SdkLowState>> publisher;
  std::unique_ptr<unitree::robot::ChannelSubscriber<SdkLowCmd>> subscriber;
};
SimulatedRobotChannel::SimulatedRobotChannel(int domain, const std::string& interface, CommandHandler handler) : impl_(std::make_unique<Impl>()) {
  requireSimulationChannel(domain, interface);
  joinDds(domain, interface);
  impl_->handler = std::move(handler);
  impl_->publisher = std::make_unique<unitree::robot::ChannelPublisher<SdkLowState>>("rt/lowstate");
  impl_->publisher->InitChannel();
  Impl* p = impl_.get();
  p->subscriber = std::make_unique<unitree::robot::ChannelSubscriber<SdkLowCmd>>("rt/lowcmd");
  p->subscriber->InitChannel(
      [p](const void* message) {
        const std::int64_t now = monotonicNs();
        const std::lock_guard<std::mutex> lock(p->mutex);
        if (p->closed) return;
        toImage(*static_cast<const SdkLowCmd*>(message), p->command);
        if (p->handler) p->handler(p->command, now);
      },
      1);
}
SimulatedRobotChannel::~SimulatedRobotChannel() {
  {
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->closed = true;
  }
  (void)impl_.release();
}
bool SimulatedRobotChannel::publish(LowStateImage& state) {
  state.crc = crcOf(state);
  return publishRaw(state);
}
bool SimulatedRobotChannel::publishRaw(const LowStateImage& state) {
  toSdk(state, impl_->message);
  return impl_->publisher->Write(impl_->message);
}

}  // namespace hc::hw
