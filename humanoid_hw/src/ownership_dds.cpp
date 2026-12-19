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



}  // namespace hc::hw
