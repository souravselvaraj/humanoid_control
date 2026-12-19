#include "humanoid_hw/mode_release.hpp"

#include "humanoid_hw/low_state_observer.hpp"

#include <unitree/robot/b2/motion_switcher/motion_switcher_api.hpp>
#include <unitree/robot/client/client.hpp>

namespace hc::hw {

namespace {
// CheckMode and ReleaseMode, nothing else registered (see the header).
class ReleaseClient : public unitree::robot::Client {
 public:
  ReleaseClient() : unitree::robot::Client(unitree::robot::b2::MOTION_SWITCHER_SERVICE_NAME, false) {}
  void Init() override {
    SetApiVersion(unitree::robot::b2::MOTION_SWITCHER_API_VERSION);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(kModeApiCheck);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(kModeApiRelease);
  }
  std::int32_t check(std::string& data) { return Call(kModeApiCheck, std::string(), data); }
  std::int32_t release(std::string& data) { return Call(kModeApiRelease, std::string(), data); }
  std::int32_t other(std::int32_t api, std::string& data) { return Call(api, std::string(), data); }
};
}  // namespace

struct ModeRelease::Impl {
  std::unique_ptr<ReleaseClient> client;
};

ModeRelease::ModeRelease(int domain, const std::string& interface, double timeout_s, const RobotNetwork* network) : impl_(std::make_unique<Impl>()) {
  requireQueryChannel(domain, interface, network);  // loopback, or exactly a checked robot network (D-074)
  joinDds(domain, interface);
  impl_->client = std::make_unique<ReleaseClient>();
  impl_->client->SetTimeout(static_cast<float>(timeout_s));
  impl_->client->Init();
}
ModeRelease::~ModeRelease() { (void)impl_.release(); }  // DDS entities live as long as the process (see LowStateObserver)

ModeAnswer ModeRelease::check() {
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
std::int32_t ModeRelease::release() {
  std::string data;
  return impl_->client->release(data);
}
std::int32_t ModeRelease::probeOtherApi(std::int32_t api) {
  std::string data;
  return impl_->client->other(api, data);
}

}  // namespace hc::hw
