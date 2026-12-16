// The DDS side of the hardware interface over the loopback interface, against a simulated robot in the same process (M12).
// Domain 77 on "lo": nothing here can reach a robot, and the command channel refuses to be pointed at one.
#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/dds_robot_io.hpp"
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/publisher_watch.hpp"
#include "humanoid_hw/tick_pacer.hpp"
#include "humanoid_hw/wire.hpp"

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <functional>
#include <memory>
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

// The images' field offsets are those of the SDK's C++ messages, whose memory the firmware's checksum is defined on (as far
// as the SDK's own examples show). The SDK's members are private: their addresses come from its accessors.
TEST(HwDds, FieldOffsetsMatchTheSdkMessages) {
  unitree_hg::msg::dds_::LowCmd_ c;
  auto inC = [&c](const auto& field) { return static_cast<std::size_t>(reinterpret_cast<const char*>(&field) - reinterpret_cast<const char*>(&c)); };
  EXPECT_EQ(inC(c.mode_pr()), offsetof(LowCmdImage, mode_pr));
  EXPECT_EQ(inC(c.mode_machine()), offsetof(LowCmdImage, mode_machine));
  EXPECT_EQ(inC(c.reserve()), offsetof(LowCmdImage, reserve));
  EXPECT_EQ(inC(c.crc()), offsetof(LowCmdImage, crc));
  unitree_hg::msg::dds_::LowState_ s;
  auto inS = [&s](const auto& field) { return static_cast<std::size_t>(reinterpret_cast<const char*>(&field) - reinterpret_cast<const char*>(&s)); };
  EXPECT_EQ(inS(s.version()), offsetof(LowStateImage, version));
  EXPECT_EQ(inS(s.mode_pr()), offsetof(LowStateImage, mode_pr));
  EXPECT_EQ(inS(s.mode_machine()), offsetof(LowStateImage, mode_machine));
  EXPECT_EQ(inS(s.tick()), offsetof(LowStateImage, tick));
  EXPECT_EQ(inS(s.wireless_remote()), offsetof(LowStateImage, wireless_remote));
  EXPECT_EQ(inS(s.reserve()), offsetof(LowStateImage, reserve));
  EXPECT_EQ(inS(s.crc()), offsetof(LowStateImage, crc));
  const std::size_t imu = offsetof(LowStateImage, imu);
  EXPECT_EQ(inS(s.imu_state().quaternion()), imu + offsetof(ImuImage, quaternion));
  EXPECT_EQ(inS(s.imu_state().gyroscope()), imu + offsetof(ImuImage, gyroscope));
  EXPECT_EQ(inS(s.imu_state().accelerometer()), imu + offsetof(ImuImage, accelerometer));
  EXPECT_EQ(inS(s.imu_state().rpy()), imu + offsetof(ImuImage, rpy));
  EXPECT_EQ(inS(s.imu_state().temperature()), imu + offsetof(ImuImage, temperature));
  for (std::size_t i = 0; i < kSlots; ++i) {
    const std::size_t mc = offsetof(LowCmdImage, motor) + i * sizeof(MotorCmdImage), ms = offsetof(LowStateImage, motor) + i * sizeof(MotorStateImage);
    auto& a = c.motor_cmd()[i];  // not const: the const accessors return copies
    EXPECT_EQ(inC(a.mode()), mc + offsetof(MotorCmdImage, mode));
    EXPECT_EQ(inC(a.q()), mc + offsetof(MotorCmdImage, q));
    EXPECT_EQ(inC(a.dq()), mc + offsetof(MotorCmdImage, dq));
    EXPECT_EQ(inC(a.tau()), mc + offsetof(MotorCmdImage, tau));
    EXPECT_EQ(inC(a.kp()), mc + offsetof(MotorCmdImage, kp));
    EXPECT_EQ(inC(a.kd()), mc + offsetof(MotorCmdImage, kd));
    EXPECT_EQ(inC(a.reserve()), mc + offsetof(MotorCmdImage, reserve));
    auto& m = s.motor_state()[i];
    EXPECT_EQ(inS(m.mode()), ms + offsetof(MotorStateImage, mode));
    EXPECT_EQ(inS(m.q()), ms + offsetof(MotorStateImage, q));
    EXPECT_EQ(inS(m.dq()), ms + offsetof(MotorStateImage, dq));
    EXPECT_EQ(inS(m.ddq()), ms + offsetof(MotorStateImage, ddq));
    EXPECT_EQ(inS(m.tau_est()), ms + offsetof(MotorStateImage, tau_est));
    EXPECT_EQ(inS(m.temperature()), ms + offsetof(MotorStateImage, temperature));
    EXPECT_EQ(inS(m.vol()), ms + offsetof(MotorStateImage, vol));
    EXPECT_EQ(inS(m.sensor()), ms + offsetof(MotorStateImage, sensor));
    EXPECT_EQ(inS(m.motorstate()), ms + offsetof(MotorStateImage, motorstate));
    EXPECT_EQ(inS(m.reserve()), ms + offsetof(MotorStateImage, reserve));
  }
}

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
  std::uint64_t seq = 0;
  auto exchange = [&](LowCmdImage c) {  // what arrives for a command, and its certificate
    const long before = commands.load();
    const CommandStamp stamp{++seq, monotonicNs()};
    const Certificate r = channel.send(c, stamp, monotonicNs());
    EXPECT_TRUE(waitFor([&] { return commands.load() > before; }));
    const std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(std::memcmp(&command, &c, sizeof command), 0);
    EXPECT_EQ(crcOf(command), command.crc);
    return std::make_pair(r, command);
  };
  ASSERT_TRUE(waitFor([&] {
    LowCmdImage damp = certifier.dampingCommand();
    channel.send(damp, {}, monotonicNs());
    return commands.load() > 0;
  }));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));  // let the discovery duplicates drain
  auto [r0, c0] = exchange(hold());  // not armed
  EXPECT_FALSE(r0.passed);
  EXPECT_TRUE(CommandCertifier::isDamping(c0));
  ASSERT_TRUE(certifier.observe(sent, monotonicNs()));
  EXPECT_FALSE(certifier.arm(monotonicNs()));  // the pattern fills the motors' fault codes too
  for (MotorStateImage& m : sent.motor) m.motorstate = 0;
  sent.tick += 1;
  sent.crc = crcOf(sent);
  ASSERT_TRUE(certifier.observe(sent, monotonicNs()));
  ASSERT_TRUE(certifier.arm(monotonicNs()));
  auto [r1, c1] = exchange(hold());
  EXPECT_TRUE(r1.passed) << describeCommandFaults(r1.faults);
  EXPECT_FALSE(CommandCertifier::isDamping(c1));
  EXPECT_EQ(c1.motor[3].kp, 13.0f);
}

// DdsRobotIO against a simulated robot that publishes at 500 Hz: commands flow while both sides live; each way the link or
// the control thread can die ends in damping, which then stays until it is armed again.
TEST(HwDds, RobotIoEndsInDampingWhenEitherSideDies) {
  const std::vector<std::string> joints{"left_hip_pitch_joint", "left_knee_joint", "right_knee_joint", "right_elbow_joint"};
  const std::vector<int> slots = slotsOf(joints);
  std::mutex mutex;
  LowCmdImage command;
  std::int64_t command_ns = 0;
  std::atomic<long> commands{0}, bad_checksums{0};
  SimulatedRobotChannel plant(kDomain, "lo", [&](const LowCmdImage& c, std::int64_t t) {
    const std::lock_guard<std::mutex> lock(mutex);
    command = c;
    command_ns = t;
    ++commands;
    if (crcOf(c) != c.crc) ++bad_checksums;
  });
  std::atomic<bool> run{true}, frozen{false}, silent{false}, corrupt{false};
  std::thread publisher([&] {
    std::uint32_t tick = 1;
    auto next = std::chrono::steady_clock::now();
    while (run) {
      LowStateImage s;
      s.mode_machine = kModeMachine23DofRev10;
      s.imu.quaternion = {1, 0, 0, 0};
      if (!frozen) ++tick;
      s.tick = tick;
      for (int slot : slots) s.motor[static_cast<std::size_t>(slot)].q = 0.5f;
      if (corrupt) s.imu.quaternion = {0, 0, 0, 0};
      if (!silent) plant.publish(s);
      std::this_thread::sleep_until(next += std::chrono::milliseconds(2));
    }
  });
  DdsRobotIOSettings settings;
  settings.domain = kDomain;
  settings.record = 5000;
  for (int slot : slots) settings.certifier.limits[static_cast<std::size_t>(slot)] = {true, -2.0f, 2.0f, 10.0f, 20.0f, 60.0f, 3.0f};
  const Eigen::VectorXd q_min = Eigen::VectorXd::Constant(4, -2.0), q_max = Eigen::VectorXd::Constant(4, 2.0);
  auto owner = std::make_unique<DdsRobotIO>(joints, q_min, q_max, settings);
  DdsRobotIO& io = *owner;
  EXPECT_EQ(io.jointNames(), joints);

  std::atomic<bool> control{true};
  std::atomic<long> reads{0}, skipped{0}, repeated{0};
  std::thread controller([&] {
    hc::common::RobotObservation obs;
    hc::common::MotorCommand cmd;
    cmd.resize(4);
    // Paced as in g1_dds_control: on the arrival of states (TickPacer, waitForState).
    while (run && !io.read(obs)) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    TickPacer pacer;
    pacer.start(obs.t_ns);
    std::uint64_t used = obs.seq;
    while (run) {
      io.waitForState(pacer.acceptFrom(), pacer.waitUntil());
      if (!io.read(obs)) continue;
      const TickPacer::Tick tick = pacer.begin(monotonicNs(), obs.t_ns, obs.seq > used);
      if (control && !silent && !frozen && !corrupt) {
        skipped += tick.skipped;
        repeated += obs.seq == used;
      }
      EXPECT_EQ(io.stateInfo().seq, obs.seq);
      used = obs.seq;
      if (control) {
        ++reads;
        cmd.q_des = obs.joints.q;
        cmd.kp.setConstant(20.0);
        cmd.kd.setConstant(1.0);
        cmd.tau_ff << 1.0, 2.0, 3.0, 4.0;
        io.write(cmd);
      }
    }
  });
  auto last = [&] {
    const std::lock_guard<std::mutex> lock(mutex);
    return command;
  };
  auto flowing = [&] { return commands > 0 && !CommandCertifier::isDamping(last()); };
  auto damping = [&] { return CommandCertifier::isDamping(last()); };

  ASSERT_TRUE(waitFor([&] { return reads > 50 && commands > 0; }));
  EXPECT_TRUE(damping());  // never armed
  auto arm = [&] {
    return waitFor([&] {
      io.requestArm();
      return flowing();
    });
  };
  ASSERT_TRUE(arm());
  const LowCmdImage c = last();
  for (std::size_t j = 0; j < 4; ++j) {  // by slot, with the values of the joint of that name
    EXPECT_EQ(c.motor[static_cast<std::size_t>(slots[j])].tau, static_cast<float>(j + 1));
    EXPECT_EQ(c.motor[static_cast<std::size_t>(slots[j])].q, 0.5f);
  }
  struct Death {
    const char* name;
    std::function<void(bool)> set;
    std::uint32_t expected;
  };
  const std::vector<Death> deaths{{"control thread stops", [&](bool on) { control = !on; }, kCmdStale},
                                  {"state stream stops", [&](bool on) { silent = on; }, kCmdStateStale},
                                  {"state stream repeats one message", [&](bool on) { frozen = on; }, kCmdStateStale},
                                  {"states without an orientation", [&](bool on) { corrupt = on; }, kCmdStateStale}};
  for (const Death& d : deaths) {
    ASSERT_TRUE(flowing()) << d.name;
    const std::int64_t t0 = monotonicNs();
    d.set(true);
    ASSERT_TRUE(waitFor(damping, 1.0)) << d.name;
    std::printf("  [link] %s: damping on the robot's side after %.1f ms\n", d.name, 1e-6 * static_cast<double>(monotonicNs() - t0));
    EXPECT_TRUE(waitFor([&] { return (io.writerStatus().latched_faults & d.expected) != 0; }, 1.0)) << describeCommandFaults(io.writerStatus().latched_faults);
    const long n = commands;
    EXPECT_TRUE(waitFor([&] { return commands > n + 5; }, 1.0)) << "damping keeps being sent";
    d.set(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    EXPECT_TRUE(damping()) << d.name << ": must not resume by itself";
    EXPECT_FALSE(io.writerStatus().armed);
    ASSERT_TRUE(arm()) << d.name;
  }
  const WriterStatus w = io.writerStatus();
  std::printf("  [link] %ld commands certified, %ld damped | write() to the wire: last %.0f us, max %.0f us | states received %ld\n", w.certified, w.damped,
              1e-3 * static_cast<double>(w.last_write_to_wire_ns), 1e-3 * static_cast<double>(w.max_write_to_wire_ns), io.link().timing.received);
  EXPECT_EQ(bad_checksums, 0);
  EXPECT_EQ(io.foreignPublishers(), 0);  // our own writer on rt/lowcmd is recognized as ours
  int own = 0;
  for (const Publisher& p : io.commandPublishers()) own += p.own;
  EXPECT_GE(own, 1);  // the round-trip test's channel in this process is never closed
  std::printf("  [link] control periods skipped %ld, ticks on an old state %ld of %ld\n", skipped.load(), repeated.load(), reads.load());
  // The end of the program, in the middle of normal operation: the robot's last command is damping.
  ASSERT_TRUE(flowing());
  control = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(4));  // the control thread's last write is through
  ASSERT_TRUE(flowing());
  io.stop();
  EXPECT_TRUE(waitFor(damping, 1.0));
  ASSERT_FALSE(io.stateLog().empty());
  ASSERT_FALSE(io.wireLog().empty());
  for (const WireRecord& x : io.wireLog()) {
    EXPECT_LE(x.stamp_ns, x.taken_ns);
    EXPECT_LE(x.taken_ns, x.certified_ns);
    EXPECT_LE(x.certified_ns, x.sent_ns);
  }
  run = false;
  publisher.join();
  controller.join();  // before the object it uses goes
  owner.reset();
}
