// Ownership parts over loopback DDS (D-073): the mode query answers and can do nothing but ask; the damping sender sends nothing
// but damping; the listener sees what arrives on rt/lowcmd. One process, one DDS participant (domain 79, loopback).
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/mode_release.hpp"
#include "humanoid_hw/ownership_sim.hpp"
#include "humanoid_model/robot_model.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

using namespace hc;

namespace {
constexpr int kDomain = 79;
void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
hw::DampingSettings settings() {
  static const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf");
  hw::DampingSettings s;
  for (const auto& j : robot.jointNames()) {
    const auto k = static_cast<std::size_t>(hw::slotOf(j));
    s.used[k] = true;
    s.kd[k] = 1.0f;
  }
  return s;
}
}  // namespace

TEST(HwOwnership, EverythingThatTransmitsIsLoopbackOnly) {
  EXPECT_THROW(hw::ModeQuery(kDomain, "eth0"), std::invalid_argument);
  EXPECT_THROW(hw::ModeQuery(0, "lo"), std::invalid_argument);
  EXPECT_THROW(hw::DampingSender(kDomain, "enx00e04c771a5d", settings()), std::invalid_argument);
  EXPECT_THROW(hw::SimulatedMotionSwitcher(0, "lo", "0", "ai"), std::invalid_argument);
  EXPECT_THROW(hw::ForeignCommandPublisher(kDomain, "eth0"), std::invalid_argument);
}

TEST(HwOwnership, TheModeQueryAsksAndCanDoNothingElse) {
  hw::SimulatedMotionSwitcher service(kDomain, "lo", "0", "ai");
  hw::ModeQuery query(kDomain, "lo", 2.0);
  hw::ModeAnswer a;
  for (int i = 0; i < 20 && a.code != 0; ++i, sleepMs(100)) a = query.check();  // discovery takes a moment
  ASSERT_EQ(a.code, 0);
  EXPECT_EQ(a.name, "ai");
  EXPECT_EQ(a.form, "0");
  EXPECT_EQ(a.released(), 0);
  // Release, select, silence: refused by the SDK before anything is sent; the service never hears of them.
  for (std::int32_t api : {hw::kModeApiRelease, hw::kModeApiSelect, hw::kModeApiSetSilent, hw::kModeApiGetSilent}) EXPECT_EQ(query.probeOtherApi(api), hw::kSdkApiNotRegistered) << api;
  sleepMs(300);
  EXPECT_GE(service.calls(hw::kModeApiCheck), 1);
  for (std::int32_t api : {hw::kModeApiRelease, hw::kModeApiSelect, hw::kModeApiSetSilent, hw::kModeApiGetSilent}) EXPECT_EQ(service.calls(api), 0) << api;
  EXPECT_EQ(service.name(), "ai");
  EXPECT_EQ(query.check().released(), 0);
}

TEST(HwOwnership, TheDampingSenderSendsDampingAndNothingElse) {
  const hw::DampingSettings s = settings();
  std::atomic<long> damping{0}, other{0};
  hw::LowCmdListener listener(kDomain, "lo", [&](const hw::LowCmdImage& c, std::int64_t) { (hw::dampingFaults(c, s) == 0 ? damping : other).fetch_add(1); });
  hw::DampingSender sender(kDomain, "lo", s);
  sleepMs(500);
  const hw::LowCmdImage good = hw::dampingImage(s);
  const auto knee = static_cast<std::size_t>(hw::slotOf("left_knee_joint"));
  int refused = 0;
  for (int i = 0; i < 50; ++i) {
    hw::LowCmdImage bad = good;
    switch (i % 5) {
      case 0: bad.motor[knee].kp = 10.0f; break;
      case 1: bad.motor[knee].tau = 1.0f; break;
      case 2: bad.motor[knee].kd = 4.0f; break;
      case 3: bad.motor[knee].dq = 0.5f; break;
      case 4: bad.motor[13].kd = 1.0f; break;
    }
    bad.crc = hw::crcOf(bad);
    refused += sender.send(bad, hw::monotonicNs()) != 0;
    EXPECT_EQ(sender.send(good, hw::monotonicNs()), 0u);
    sleepMs(2);
  }
  sleepMs(300);
  EXPECT_EQ(refused, 50);
  EXPECT_EQ(sender.sent(), 50);
  EXPECT_EQ(sender.refused(), 50);
  EXPECT_EQ(other.load(), 0) << "a command other than damping reached the topic";
  EXPECT_GE(damping.load(), 45);  // best-effort delivery on loopback: nearly all
  EXPECT_EQ(listener.received(), damping.load() + other.load());
}

TEST(HwOwnership, TheReleaseClientReleasesAndCanDoNothingElse) {
  EXPECT_THROW(hw::ModeRelease(kDomain, "eth0", 2.0, nullptr), std::invalid_argument);  // without a permission: loopback only
  EXPECT_THROW(hw::ModeRelease(0, "lo", 2.0, nullptr), std::invalid_argument);
  hw::SimulatedMotionSwitcher service(kDomain, "lo", "0", "ai");
  hw::ModeRelease r(kDomain, "lo", 2.0, nullptr);
  hw::ModeAnswer a;
  for (int i = 0; i < 20 && a.code != 0; ++i, sleepMs(100)) a = r.check();
  ASSERT_EQ(a.code, 0);
  EXPECT_EQ(a.name, "ai");
  // Select, set and get silent: refused by the SDK before anything is sent.
  for (std::int32_t api : {hw::kModeApiSelect, hw::kModeApiSetSilent, hw::kModeApiGetSilent}) EXPECT_EQ(r.probeOtherApi(api), hw::kSdkApiNotRegistered) << api;
  EXPECT_EQ(r.release(), 0);
  sleepMs(200);
  EXPECT_EQ(r.check().name, "");
  EXPECT_EQ(service.calls(hw::kModeApiRelease), 1);
  for (std::int32_t api : {hw::kModeApiSelect, hw::kModeApiSetSilent, hw::kModeApiGetSilent}) EXPECT_EQ(service.calls(api), 0) << api;
}

