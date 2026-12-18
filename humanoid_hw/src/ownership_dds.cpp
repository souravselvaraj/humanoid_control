#include "humanoid_hw/ownership_dds.hpp"

#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "sdk2_command.hpp"

#include <unitree/robot/b2/motion_switcher/motion_switcher_api.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/client/client.hpp>

#include <map>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace hc::hw {

namespace {
// The only client of the motion_switcher service in this project: CheckMode registered, nothing else.
class CheckModeClient : public unitree::robot::Client {
 public:
  CheckModeClient() : unitree::robot::Client(unitree::robot::b2::MOTION_SWITCHER_SERVICE_NAME, false) {}
  void Init() override {
    SetApiVersion(unitree::robot::b2::MOTION_SWITCHER_API_VERSION);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(kModeApiCheck);
  }
  std::int32_t check(std::string& data) { return Call(kModeApiCheck, std::string("{}"), data); }
  std::int32_t other(std::int32_t api, std::string& data) { return Call(api, std::string("{}"), data); }
};
}  // namespace

struct ModeQuery::Impl {
  std::unique_ptr<CheckModeClient> client;  // the SDK's client needs the DDS participant: created after joinDds
};
ModeQuery::ModeQuery(int domain, const std::string& interface, double timeout_s, const RobotNetwork* network) : impl_(std::make_unique<Impl>()) {
  requireQueryChannel(domain, interface, network);  // transmits a request: loopback, or exactly a checked robot network (D-074)
  joinDds(domain, interface);
  impl_->client = std::make_unique<CheckModeClient>();
  impl_->client->SetTimeout(static_cast<float>(timeout_s));
  impl_->client->Init();
}
ModeQuery::~ModeQuery() { (void)impl_.release(); }  // DDS entities live as long as the process (see LowStateObserver)
ModeAnswer ModeQuery::check() {
  ModeAnswer a;
  std::string data;
  a.code = impl_->client->check(data);
  if (a.code == 0) {
    try {
      unitree::robot::b2::JsonizeModeName m;
      unitree::common::FromJsonString(data, m);
      a.name = m.name;
      a.form = m.form;
    } catch (const std::exception&) {
      a.code = -2;  // an answer that cannot be read is no answer
    }
  }
  return a;
}
std::int32_t ModeQuery::probeOtherApi(std::int32_t api_id) {
  std::string data;
  return impl_->client->other(api_id, data);
}

struct LowCmdListener::Impl {
  std::mutex mutex;
  bool closed = false;  // set by the destructor: the SDK's subscription is never closed and may still deliver (D-067)
  Handler handler;
  std::atomic<long> received{0};
  std::atomic<std::int64_t> last{0};
  LowCmdImage image;
  std::unique_ptr<unitree::robot::ChannelSubscriber<SdkLowCmd>> subscriber;
};
LowCmdListener::LowCmdListener(int domain, const std::string& interface, Handler handler) : impl_(std::make_unique<Impl>()) {
  joinDds(domain, interface);  // listening only
  impl_->handler = std::move(handler);
  Impl* p = impl_.get();
  p->subscriber = std::make_unique<unitree::robot::ChannelSubscriber<SdkLowCmd>>("rt/lowcmd");
  p->subscriber->InitChannel(
      [p](const void* message) {
        const std::int64_t now = monotonicNs();
        const std::lock_guard<std::mutex> lock(p->mutex);
        if (p->closed) return;
        p->received.fetch_add(1, std::memory_order_relaxed);
        p->last.store(now, std::memory_order_relaxed);
        if (p->handler) {
          toImage(*static_cast<const SdkLowCmd*>(message), p->image);
          p->handler(p->image, now);
        }
      },
      1);
}
LowCmdListener::~LowCmdListener() {
  {
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->closed = true;  // from now on its handler (and whatever it refers to) is never called again
  }
  (void)impl_.release();
}
long LowCmdListener::received() const { return impl_->received.load(std::memory_order_relaxed); }
std::int64_t LowCmdListener::lastNs() const { return impl_->last.load(std::memory_order_relaxed); }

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
