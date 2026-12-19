// The launch gate's pure parts (D-074), in every build: which interface counts as the robot's network, the loopback rule, the
// ownership conditions shared with stage 2a, the operator's confirmation, what --hardware refuses, and that nothing outside the
// robot build's factories can make a permission. No network, no DDS.
#include "humanoid_hw/launch_gate.hpp"
#include "humanoid_hw/state_receiver.hpp"

#include <gtest/gtest.h>

#include <string>
#include <type_traits>

using namespace hc;

namespace {
constexpr std::uint32_t ip(unsigned a, unsigned b, unsigned c, unsigned d) { return (a << 24) | (b << 16) | (c << 8) | d; }
const std::vector<hw::InterfaceInfo> kTable = {
    {"lo", true, {ip(127, 0, 0, 1)}},
    {"enx00e04c771a5d", true, {ip(192, 168, 123, 222)}},  // the owner's robot link of 2026-12-16/17
    {"wlo1", true, {ip(192, 168, 1, 23)}},
    {"eth0", false, {ip(192, 168, 123, 10)}},
    {"enp1", true, {}},
    {"enp2", true, {ip(192, 168, 124, 5), ip(10, 0, 0, 2)}},
    {"enp3", true, {ip(10, 0, 0, 3), ip(192, 168, 123, 99)}},
};
hw::DampingInputs good() {
  hw::DampingInputs in;
  in.now_ns = 1'000'000'000;
  in.have_state = true;
  in.state_ns = in.now_ns - 1'000'000;
  in.usable_rate = 1000.0;
  in.foreign_writers = 0;
  in.mode_released = 1;
  return in;
}
hw::ControllerRequest goodRequest() {
  hw::ControllerRequest r;
  r.hardware = r.robot = r.deployment = r.terminal = r.supported = true;
  r.duration_s = 20.0;
  return r;
}
}  // namespace

TEST(LaunchGate, OnlyAnInterfaceThatIsUpWithAnAddressOnTheRobotsNetwork) {
  EXPECT_EQ(hw::robotInterfaceProblem("enx00e04c771a5d", kTable), nullptr);
  EXPECT_EQ(hw::robotInterfaceProblem("enp3", kTable), nullptr);  // any of its addresses
  EXPECT_NE(hw::robotInterfaceProblem("", kTable), nullptr);
  EXPECT_NE(hw::robotInterfaceProblem("lo", kTable), nullptr);
  EXPECT_NE(hw::robotInterfaceProblem("wlo1", kTable), nullptr);
  EXPECT_NE(hw::robotInterfaceProblem("eth0", kTable), nullptr);  // down
  EXPECT_NE(hw::robotInterfaceProblem("enp1", kTable), nullptr);  // no address
  EXPECT_NE(hw::robotInterfaceProblem("enp2", kTable), nullptr);  // 192.168.124.x is not 192.168.123.x
  EXPECT_NE(hw::robotInterfaceProblem("nonexistent0", kTable), nullptr);
  EXPECT_STREQ(hw::robotInterfaceProblem("eth0", kTable), "the interface is not up");
}

TEST(LaunchGate, WithoutAPermissionEverythingIsLoopbackOnly) {
  EXPECT_NO_THROW(hw::requireSimulationChannel(77, "lo"));
  EXPECT_THROW(hw::requireSimulationChannel(0, "lo"), std::invalid_argument);
  EXPECT_THROW(hw::requireSimulationChannel(77, "enx00e04c771a5d"), std::invalid_argument);
  EXPECT_NO_THROW(hw::requireCommandChannel(77, "lo", nullptr));
  EXPECT_THROW(hw::requireCommandChannel(0, "enx00e04c771a5d", nullptr), std::invalid_argument);
  EXPECT_THROW(hw::requireQueryChannel(0, "enx00e04c771a5d", nullptr), std::invalid_argument);
  // Nothing but the robot build's two factories can make a permission: no public constructor of any kind but copying one.
  static_assert(!std::is_default_constructible_v<hw::RobotNetwork>);
  static_assert(!std::is_constructible_v<hw::RobotNetwork, int, std::string, bool>);
  static_assert(!std::is_default_constructible_v<hw::RobotLink>);
  static_assert(!std::is_constructible_v<hw::RobotLink, hw::RobotNetwork>);
}

TEST(LaunchGate, OwnershipConditionsInOrder) {
  EXPECT_EQ(hw::ownershipNotOk(good(), 0.010, 900.0), nullptr);
  auto with = [](auto change) {
    hw::DampingInputs in = good();
    change(in);
    return hw::ownershipNotOk(in, 0.010, 900.0);
  };
  EXPECT_STREQ(with([](auto& in) { in.have_state = false; }), "no usable state");
  EXPECT_STREQ(with([](auto& in) { in.state_faults = hw::kStateCrc; }), "the newest message is not usable");
  EXPECT_EQ(with([](auto& in) { in.state_faults = hw::kStateRepeated; }), nullptr);  // normal for the robot (D-071)
  EXPECT_STREQ(with([](auto& in) { in.state_faults = hw::kStateMotorFault; }), "a motor reports a fault code");
  EXPECT_STREQ(with([](auto& in) { in.state_ns = in.now_ns - 11'000'000; }), "the newest usable state is too old");
  EXPECT_STREQ(with([](auto& in) { in.usable_rate = 899.0; }), "too few usable states per second");
  EXPECT_STREQ(with([](auto& in) { in.foreign_writers = -1; }), "not known yet who else writes on rt/lowcmd");
  EXPECT_STREQ(with([](auto& in) { in.foreign_writers = 1; }), "somebody else writes on rt/lowcmd");
  EXPECT_STREQ(with([](auto& in) { in.foreign_traffic = true; }), "LowCmd messages from somebody else arrive");
  EXPECT_STREQ(with([](auto& in) { in.mode_released = -1; }), "the robot's motion controller: no answer");
  EXPECT_STREQ(with([](auto& in) { in.mode_released = 0; }), "the robot's motion controller is active");
}

TEST(LaunchGate, TheConfirmationIsEveryLineInOrderAfterTheQuestion) {
  hw::Confirmation c({"4711", "1968971c"});
  EXPECT_FALSE(c.feed("4711", false));  // before the question: ignored
  EXPECT_FALSE(c.feed("1968971c", true));
  EXPECT_FALSE(c.feed("4711", true));
  EXPECT_FALSE(c.feed("4712", true));  // wrong: starts over
  EXPECT_FALSE(c.feed("1968971c", true));
  EXPECT_FALSE(c.feed("4711\r", true));
  EXPECT_FALSE(c.feed("4711", true));  // the first line again: still the first
  EXPECT_TRUE(c.feed("1968971c ", true));
  EXPECT_TRUE(c.done());
  EXPECT_TRUE(c.feed("anything", true));  // stays confirmed
  hw::Confirmation one({"4711"});
  EXPECT_TRUE(one.feed("4711", true));
  hw::Confirmation none({});
  EXPECT_FALSE(none.feed("", true));
  EXPECT_FALSE(none.done());
}

TEST(LaunchGate, WhatHardwareRefuses) {
  hw::ControllerRequest plain;  // no --hardware: nothing to refuse here
  EXPECT_EQ(hw::robotRunRefusal(plain), nullptr);
  EXPECT_EQ(hw::robotRunRefusal(goodRequest()), nullptr);
  auto refused = [](auto change) {
    hw::ControllerRequest r = goodRequest();
    change(r);
    return hw::robotRunRefusal(r) != nullptr;
  };
  EXPECT_TRUE(refused([](auto& r) { r.deployment = false; }));
  EXPECT_TRUE(refused([](auto& r) { r.configured = true; }));
  EXPECT_TRUE(refused([](auto& r) { r.fault_injection = true; }));
  EXPECT_TRUE(refused([](auto& r) { r.domain_given = true; }));
  EXPECT_FALSE(refused([](auto& r) { r.domain_given = true, r.robot = false; }));  // a rehearsal names its loopback domain
  EXPECT_TRUE(refused([](auto& r) { r.mpc_cpus = true; }));
  EXPECT_TRUE(refused([](auto& r) { r.supported = false; }));                    // on the robot only from the posture stage
  EXPECT_FALSE(refused([](auto& r) { r.supported = false, r.robot = false; }));  // a rehearsal may start standing
  EXPECT_TRUE(refused([](auto& r) { r.terminal = false; }));
  EXPECT_TRUE(refused([](auto& r) { r.duration_s = 0.0; }));
  EXPECT_TRUE(refused([](auto& r) { r.duration_s = 120.5; }));
  EXPECT_FALSE(refused([](auto& r) { r.duration_s = 120.0; }));
}
