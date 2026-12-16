// The DDS side of the hardware interface over the loopback interface, against a simulated robot in the same process (M12).
// Domain 77 on "lo": nothing here can reach a robot, and the command channel refuses to be pointed at one.
#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/wire.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <mutex>
#include <random>
#include <stdexcept>
#include <thread>

using namespace hc::hw;

namespace {
constexpr int kDomain = 77;

bool waitFor(const std::function<bool()>& done, double seconds = 5.0) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return done();
}
CertifierSettings envelope() {
  CertifierSettings c;
  for (int i : {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 15, 16, 17, 18, 19, 22, 23, 24, 25, 26})
    c.limits[static_cast<std::size_t>(i)] = {true, -2.0f, 2.0f, 10.0f, 20.0f, 60.0f, 3.0f};
  return c;
}
// Every field of the message distinct and nonzero, the padding zero.
LowStateImage patterned(std::uint32_t tick) {
  std::mt19937 engine(tick);
  auto rng = [&engine] { return static_cast<std::uint32_t>(engine()); };
  std::uniform_real_distribution<float> u(-1.0f, 1.0f);
  LowStateImage s;
  s.version = {rng(), rng()};
  s.mode_machine = kModeMachine23DofRev10;
  s.tick = tick;
  s.imu.quaternion = {1, 0, 0, 0};
  for (float& x : s.imu.gyroscope) x = u(engine);
  for (float& x : s.imu.accelerometer) x = u(engine);
  for (float& x : s.imu.rpy) x = u(engine);
  s.imu.temperature = static_cast<std::int16_t>(rng() % 90);
  for (MotorStateImage& m : s.motor) {
    m.mode = static_cast<std::uint8_t>(rng() % 2);
    m.q = u(engine);
    m.dq = u(engine);
    m.ddq = u(engine);
    m.tau_est = u(engine);
    m.temperature = {static_cast<std::int16_t>(rng() % 90), static_cast<std::int16_t>(rng() % 90)};
    m.vol = u(engine);
    m.sensor = {rng(), rng()};
    m.motorstate = rng();
    for (std::uint32_t& r : m.reserve) r = rng();
  }
  for (std::uint8_t& b : s.wireless_remote) b = static_cast<std::uint8_t>(rng());
  for (std::uint32_t& r : s.reserve) r = rng();
  return s;
}
}  // namespace

// The restriction that keeps this code away from the robot: checked before DDS is touched.
TEST(HwDds, CommandsAreLimitedToTheLoopbackInterface) {
  CommandCertifier certifier(envelope());
  for (const char* interface : {"eth0", "enp2s0", "wlo1", "", "lo0", "LO"}) EXPECT_THROW(LowCmdChannel(kDomain, interface, certifier), std::invalid_argument) << interface;
  EXPECT_THROW(LowCmdChannel(0, "lo", certifier), std::invalid_argument);  // the robot's domain
  EXPECT_THROW(SimulatedRobotChannel(0, "lo", nullptr), std::invalid_argument);
  EXPECT_THROW(SimulatedRobotChannel(kDomain, "eth0", nullptr), std::invalid_argument);
}

// Both messages arrive byte for byte with a valid checksum; a rejected command arrives as damping.
TEST(HwDds, RoundTripOverLoopback) {
  std::mutex mutex;
  LowStateImage state;
  LowCmdImage command;
  std::atomic<long> states{0}, commands{0};
  SimulatedRobotChannel plant(kDomain, "lo", [&](const LowCmdImage& c, std::int64_t) {
    const std::lock_guard<std::mutex> lock(mutex);
    command = c;
    ++commands;
  });
  LowStateObserver observer(kDomain, "lo", [&](const LowStateImage& s, std::int64_t) {
    const std::lock_guard<std::mutex> lock(mutex);
    state = s;
    ++states;
  });
  EXPECT_THROW(joinDds(kDomain + 1, "lo"), std::logic_error);  // one participant per process

  LowStateImage sent = patterned(1);
  ASSERT_TRUE(waitFor([&] {  // discovery takes a moment
    plant.publish(sent);
    return states.load() > 0;
  }));
  for (std::uint32_t tick = 2; tick < 50; ++tick) {
    sent = patterned(tick);
    const long before = states.load();
    plant.publish(sent);
    ASSERT_TRUE(waitFor([&] {
      const std::lock_guard<std::mutex> lock(mutex);
      return states.load() > before && state.tick == tick;
    })) << tick;
    const std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(std::memcmp(&state, &sent, sizeof state), 0);
    EXPECT_EQ(crcOf(state), state.crc);
  }

  CommandCertifier certifier(envelope());
  LowCmdChannel channel(kDomain, "lo", certifier);
  auto hold = [&] {
    LowCmdImage c;
    c.mode_machine = kModeMachine23DofRev10;
    for (std::size_t i = 0; i < kSlots; ++i)
      if (envelope().limits[i].used) {
        c.motor[i].mode = 1;
        c.motor[i].q = sent.motor[i].q;
        c.motor[i].dq = sent.motor[i].dq;
        c.motor[i].tau = 0.01f * static_cast<float>(i + 1);
        c.motor[i].kp = 10.0f + static_cast<float>(i);
        c.motor[i].kd = 1.0f;
      }
    return c;
  };
  auto exchange = [&](LowCmdImage c) {  // what arrives for a command, and its certificate
    const long before = commands.load();
    const Certificate r = channel.send(c, monotonicNs());
    EXPECT_TRUE(waitFor([&] { return commands.load() > before; }));
    const std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(std::memcmp(&command, &c, sizeof command), 0);
    EXPECT_EQ(crcOf(command), command.crc);
    return std::make_pair(r, command);
  };
  ASSERT_TRUE(waitFor([&] {
    LowCmdImage damp = certifier.dampingCommand();
    channel.send(damp, monotonicNs());
    return commands.load() > 0;
  }));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));  // let the discovery duplicates drain
  auto [r0, c0] = exchange(hold());  // not armed
  EXPECT_FALSE(r0.passed);
  EXPECT_TRUE(CommandCertifier::isDamping(c0));
  certifier.observe(sent, monotonicNs());
  ASSERT_TRUE(certifier.arm(monotonicNs()));
  certifier.observe(sent, monotonicNs());
  auto [r1, c1] = exchange(hold());
  EXPECT_TRUE(r1.passed) << describeCommandFaults(r1.faults);
  EXPECT_FALSE(CommandCertifier::isDamping(c1));
  EXPECT_EQ(c1.motor[3].kp, 13.0f);
}
