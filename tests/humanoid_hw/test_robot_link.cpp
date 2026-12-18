// ROBOT BUILD ONLY (HC_ROBOT_NETWORK, D-074): the two factories of launch_gate.hpp and the classes that accept their permissions.
// Never on a real interface: the robot's network only with a name that does not exist (refused before anything joins DDS),
// everything else as a rehearsal on loopback (domain 81) against the simulated services.
#include "humanoid_hw/dds_robot_io.hpp"
#include "humanoid_hw/launch_gate.hpp"
#include "humanoid_hw/ownership_sim.hpp"
#include "humanoid_model/robot_model.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

using namespace hc;

namespace {
constexpr int kDomain = 81;
void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
hw::DampingInputs good() {
  hw::DampingInputs in;
  in.now_ns = hw::monotonicNs();
  in.have_state = true;
  in.state_ns = in.now_ns;
  in.usable_rate = 1000.0;
  in.foreign_writers = 0;
  in.mode_released = 1;
  in.confirmed = true;
  return in;
}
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

TEST(RobotLink, TheRobotsNetworkIsCheckedBeforeAnythingJoinsIt) {
  EXPECT_THROW(hw::openRobotNetwork("nonexistent0", false, 0), std::invalid_argument);
  EXPECT_THROW(hw::openRobotNetwork("lo", false, 0), std::invalid_argument);  // loopback is not the robot's network
  EXPECT_THROW(hw::openRobotNetwork("", false, 0), std::invalid_argument);
  EXPECT_THROW(hw::openRobotNetwork("lo", true, 0), std::invalid_argument);  // a rehearsal never uses domain 0
  EXPECT_THROW(hw::openRobotNetwork("nonexistent0", true, kDomain), std::invalid_argument);
  const hw::RobotNetwork n = hw::openRobotNetwork("lo", true, kDomain);
  EXPECT_TRUE(n.rehearsal());
  EXPECT_EQ(n.domain(), kDomain);
  EXPECT_EQ(n.interface(), "lo");
}

TEST(RobotLink, GrantedOnlyWithTheConditionsAndTheConfirmation) {
  const hw::RobotNetwork n = hw::openRobotNetwork("lo", true, kDomain);
  EXPECT_NO_THROW(hw::grantRobotLink(n, good(), 0.010, 900.0));
  hw::DampingInputs in = good();
  in.confirmed = false;
  EXPECT_THROW(hw::grantRobotLink(n, in, 0.010, 900.0), std::invalid_argument);
  in = good();
  in.signal = true;
  EXPECT_THROW(hw::grantRobotLink(n, in, 0.010, 900.0), std::invalid_argument);
  in = good();
  in.foreign_writers = 1;
  EXPECT_THROW(hw::grantRobotLink(n, in, 0.010, 900.0), std::invalid_argument);
  in = good();
  in.mode_released = 0;
  EXPECT_THROW(hw::grantRobotLink(n, in, 0.010, 900.0), std::invalid_argument);
  in = good();
  in.usable_rate = 500.0;
  EXPECT_THROW(hw::grantRobotLink(n, in, 0.010, 900.0), std::invalid_argument);
}

TEST(RobotLink, ALinkOpensExactlyItsNetworkAndNothingElse) {
  const hw::RobotNetwork n = hw::openRobotNetwork("lo", true, kDomain);
  const hw::RobotLink link = hw::grantRobotLink(n, good(), 0.010, 900.0);
  EXPECT_NO_THROW(hw::requireCommandChannel(kDomain, "lo", &link));
  EXPECT_THROW(hw::requireCommandChannel(kDomain + 1, "lo", &link), std::invalid_argument);
  EXPECT_THROW(hw::requireCommandChannel(kDomain, "enx00e04c771a5d", &link), std::invalid_argument);
  EXPECT_THROW(hw::requireQueryChannel(0, "lo", &n), std::invalid_argument);
  hw::CertifierSettings c;
  c.limits[0] = {true, -1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f};  // a certifier needs at least one slot
  c.damping_kd = 1.0f;                                      // ... and a damping gain within its limits
  hw::CommandCertifier certifier(c);
  EXPECT_THROW(hw::LowCmdChannel(kDomain + 1, "lo", certifier, "rt/lowcmd", &link), std::invalid_argument);
  EXPECT_THROW(hw::DampingSender(0, "lo", settings(), &link), std::invalid_argument);
  // With a link, conflicts are refused, always.
  static const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf");
  hw::DdsRobotIOSettings io;
  io.domain = kDomain;
  io.interface = "lo";
  io.link = &link;
  io.refuse_conflicts = false;
  EXPECT_THROW(hw::DdsRobotIO(robot.jointNames(), robot.limits().q_min, robot.limits().q_max, io), std::invalid_argument);
}

TEST(RobotLink, TheRehearsalPathCarriesDampingAndAsksTheMode) {
  const hw::RobotNetwork n = hw::openRobotNetwork("lo", true, kDomain);
  hw::SimulatedMotionSwitcher service(kDomain, "lo", "0", "");
  hw::ModeQuery query(kDomain, "lo", 2.0, &n);
  hw::ModeAnswer a;
  for (int i = 0; i < 20 && a.code != 0; ++i, sleepMs(100)) a = query.check();
  ASSERT_EQ(a.code, 0);
  EXPECT_EQ(a.released(), 1);
  const hw::RobotLink link = hw::grantRobotLink(n, good(), 0.010, 900.0);
  const hw::DampingSettings s = settings();
  std::atomic<long> damping{0}, other{0};
  hw::LowCmdListener listener(kDomain, "lo", [&](const hw::LowCmdImage& c, std::int64_t) { (hw::dampingFaults(c, s) == 0 ? damping : other).fetch_add(1); });
  hw::DampingSender sender(kDomain, "lo", s, &link);
  sleepMs(500);
  const hw::LowCmdImage d = hw::dampingImage(s);
  hw::LowCmdImage stiff = d;
  stiff.motor[static_cast<std::size_t>(hw::slotOf("left_knee_joint"))].kp = 10.0f;
  stiff.crc = hw::crcOf(stiff);
  for (int i = 0; i < 20; ++i, sleepMs(2)) {
    EXPECT_EQ(sender.send(d, hw::monotonicNs()), 0u);
    EXPECT_NE(sender.send(stiff, hw::monotonicNs()), 0u);
  }
  sleepMs(300);
  EXPECT_EQ(other.load(), 0);
  EXPECT_GE(damping.load(), 18);
  for (std::int32_t api : {hw::kModeApiRelease, hw::kModeApiSelect, hw::kModeApiSetSilent}) EXPECT_EQ(service.calls(api), 0) << api;
}
