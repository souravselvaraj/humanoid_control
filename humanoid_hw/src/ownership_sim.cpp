// The robot's motion_switcher service and its own controller, SIMULATED (D-073): for g1_dds_plant and the tests only, in the
// library humanoid_hw_simulated, which no program that may command the robot links. Loopback only, in every build.
#include "humanoid_hw/ownership_sim.hpp"

#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "sdk2_command.hpp"

#include <unitree/robot/b2/motion_switcher/motion_switcher_api.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/server/server.hpp>

#include <map>
#include <mutex>
#include <utility>

namespace hc::hw {

namespace {
class MotionSwitcherServer : public unitree::robot::Server {
 public:
  MotionSwitcherServer(std::string form, std::string name) : unitree::robot::Server(unitree::robot::b2::MOTION_SWITCHER_SERVICE_NAME), form_(std::move(form)), name_(std::move(name)) {}
  void Init() override {
    SetApiVersion(unitree::robot::b2::MOTION_SWITCHER_API_VERSION);
    for (std::int32_t api : {kModeApiCheck, kModeApiSelect, kModeApiRelease, kModeApiSetSilent, kModeApiGetSilent})
      RegistHandler(api, [this, api](const std::string& parameter, std::string& data) { return handle(api, parameter, data); });
  }
  long calls(std::int32_t api) const {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto it = calls_.find(api);
    return it == calls_.end() ? 0 : it->second;
  }
  std::string name() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return name_;
  }
  void setName(const std::string& n) {
    const std::lock_guard<std::mutex> lock(mutex_);
    name_ = n;
  }

 private:
  std::int32_t handle(std::int32_t api, const std::string& parameter, std::string& data) {
    const std::lock_guard<std::mutex> lock(mutex_);
    ++calls_[api];
    if (api == kModeApiRelease) name_.clear();
    if (api == kModeApiSelect) {
      unitree::robot::b2::JsonizeModeName m;
      unitree::common::FromJsonString(parameter, m);
      name_ = m.name;
    }
    unitree::robot::b2::JsonizeModeName m;
    m.name = name_;
    m.form = form_;
    data = unitree::common::ToJsonString(m);
    return 0;
  }
  mutable std::mutex mutex_;
  std::map<std::int32_t, long> calls_;
  std::string form_, name_;
};
}  // namespace

struct SimulatedMotionSwitcher::Impl {
  std::unique_ptr<MotionSwitcherServer> server;
};
SimulatedMotionSwitcher::SimulatedMotionSwitcher(int domain, const std::string& interface, const std::string& form, const std::string& name)
    : impl_(std::make_unique<Impl>()) {
  requireSimulationChannel(domain, interface);
  joinDds(domain, interface);
  impl_->server = std::make_unique<MotionSwitcherServer>(form, name);
  impl_->server->Init();
  impl_->server->Start(false);
}
SimulatedMotionSwitcher::~SimulatedMotionSwitcher() { (void)impl_.release(); }
long SimulatedMotionSwitcher::calls(std::int32_t api_id) const { return impl_->server->calls(api_id); }
std::string SimulatedMotionSwitcher::name() const { return impl_->server->name(); }
void SimulatedMotionSwitcher::setName(const std::string& name) { impl_->server->setName(name); }

struct ForeignCommandPublisher::Impl {
  SdkLowCmd message;
  std::unique_ptr<unitree::robot::ChannelPublisher<SdkLowCmd>> publisher;
};
ForeignCommandPublisher::ForeignCommandPublisher(int domain, const std::string& interface) : impl_(std::make_unique<Impl>()) {
  requireSimulationChannel(domain, interface);
  joinDds(domain, interface);
  impl_->publisher = std::make_unique<unitree::robot::ChannelPublisher<SdkLowCmd>>("rt/lowcmd");
  impl_->publisher->InitChannel();
}
ForeignCommandPublisher::~ForeignCommandPublisher() { (void)impl_.release(); }
bool ForeignCommandPublisher::publish(LowCmdImage c) {
  c.reserve[3] = kForeignMarker;
  c.crc = crcOf(c);
  toSdk(c, impl_->message);
  return impl_->publisher->Write(impl_->message);
}

}  // namespace hc::hw
