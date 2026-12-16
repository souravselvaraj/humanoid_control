#include "humanoid_hw/low_state_observer.hpp"

#include "sdk2_state.hpp"

#include <unitree/robot/channel/channel_subscriber.hpp>

#include <chrono>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace hc::hw {

std::int64_t monotonicNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void joinDds(int domain, const std::string& interface) {
  static std::mutex mutex;
  static bool joined = false;
  static std::pair<int, std::string> where;
  const std::lock_guard<std::mutex> lock(mutex);
  if (interface.empty()) throw std::invalid_argument("joinDds: name the network interface explicitly");
  if (joined) {
    if (where != std::make_pair(domain, interface)) throw std::logic_error("joinDds: this process already joined another DDS domain or interface");
    return;
  }
  unitree::robot::ChannelFactory::Instance()->Init(domain, interface);
  where = {domain, interface};
  joined = true;
}

struct LowStateObserver::Impl {
  std::mutex mutex;  // held during a callback, so that the destructor can wait for one in progress
  bool closed = false;
  Handler handler;
  LowStateImage image;
  std::unique_ptr<unitree::robot::ChannelSubscriber<SdkLowState>> subscriber;
};

LowStateObserver::LowStateObserver(int domain, const std::string& interface, Handler handler, const std::string& topic) : impl_(std::make_unique<Impl>()) {
  if (!handler) throw std::invalid_argument("LowStateObserver: handler required");
  joinDds(domain, interface);
  impl_->handler = std::move(handler);
  impl_->subscriber = std::make_unique<unitree::robot::ChannelSubscriber<SdkLowState>>(topic);
  Impl* p = impl_.get();
  p->subscriber->InitChannel(
      [p](const void* message) {
        const std::int64_t now = monotonicNs();
        const std::lock_guard<std::mutex> lock(p->mutex);
        if (p->closed) return;
        toImage(*static_cast<const SdkLowState*>(message), p->image);
        p->handler(p->image, now);
      },
      1);
}
// No callback runs after this returns. The DDS reader itself is left to the end of the process on purpose: closing one while
// messages arrive aborts inside the SDK's CycloneDDS now and then (assertion in EntityDelegate::prevent_callbacks).
LowStateObserver::~LowStateObserver() {
  {
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->closed = true;
  }
  (void)impl_.release();
}

}  // namespace hc::hw
