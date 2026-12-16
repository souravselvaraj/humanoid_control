// The SDK-free hardware layer (M12): message images and checksum, slot map, state decoding, and the independent command
// certifier. Nothing here opens a network connection.
#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/joint_guide.hpp"
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_hw/wire.hpp"
#include "humanoid_model/robot_model.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <random>
#include <set>
#include <string>

using namespace hc;
using namespace hc::hw;

namespace {
const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  return r;
}
constexpr std::int64_t kMs = 1000000;

// A plausible state: the standing posture, upright, every used motor enabled.
LowStateImage standing(std::uint32_t tick = 1000) {
  LowStateImage s;
  s.mode_machine = kModeMachine23DofRev10;
  s.tick = tick;
  s.imu.quaternion = {1, 0, 0, 0};
  s.imu.accelerometer = {0, 0, 9.81f};
  const Eigen::VectorXd q = robot().standingConfiguration().tail(23);
  const auto slots = slotsOf(robot().jointNames());
  for (std::size_t j = 0; j < 23; ++j) {
    s.motor[static_cast<std::size_t>(slots[j])].mode = 1;
    s.motor[static_cast<std::size_t>(slots[j])].q = static_cast<float>(q(static_cast<Eigen::Index>(j)));
  }
  s.crc = crcOf(s);
  return s;
}
StateReceiver receiver() { return StateReceiver(robot().jointNames(), robot().limits().q_min, robot().limits().q_max); }
CertifierSettings envelope() {
  CertifierSettings c;
  const auto slots = slotsOf(robot().jointNames());
  for (std::size_t j = 0; j < 23; ++j) {
    SlotLimits& l = c.limits[static_cast<std::size_t>(slots[j])];
    const auto i = static_cast<Eigen::Index>(j);
    l.used = true;
    l.q_min = static_cast<float>(robot().limits().q_min(i));
    l.q_max = static_cast<float>(robot().limits().q_max(i));
    l.dq_max = static_cast<float>(robot().limits().v_max(i));
    l.tau_max = static_cast<float>(0.5 * robot().limits().effort(i));
    l.kp_max = 100.0f;
    l.kd_max = 5.0f;
  }
  return c;
}
// Hold the measured posture with moderate gains.
LowCmdImage hold(const LowStateImage& s, float kp = 40.0f, float kd = 1.0f) {
  LowCmdImage c;
  c.mode_machine = kModeMachine23DofRev10;
  for (int slot : slotsOf(robot().jointNames())) {
    auto& m = c.motor[static_cast<std::size_t>(slot)];
    m.mode = 1;
    m.q = s.motor[static_cast<std::size_t>(slot)].q;
    m.kp = kp;
    m.kd = kd;
  }
  c.crc = crcOf(c);
  return c;
}
// A command computed at t and certified right away.
Certificate certifyAt(CommandCertifier& c, LowCmdImage& cmd, std::int64_t t) { return c.certify(cmd, {static_cast<std::uint64_t>(t), t}, t); }
std::uint32_t bigEndianWord(const char* p) {
  return (std::uint32_t{static_cast<unsigned char>(p[0])} << 24) | (std::uint32_t{static_cast<unsigned char>(p[1])} << 16) |
         (std::uint32_t{static_cast<unsigned char>(p[2])} << 8) | std::uint32_t{static_cast<unsigned char>(p[3])};
}
}  // namespace

// Vectors from an integer polynomial division (Python), whose result for "123456789" is the published check value of
// CRC-32/MPEG-2, 0x0376E6E7. The words are the bytes read most significant first.
TEST(HwWire, ChecksumMatchesIndependentVectors) {
  const std::uint32_t digits[2] = {bigEndianWord("1234"), bigEndianWord("5678")};
  EXPECT_EQ(crc32Words(digits, 8), 0x49E3C2FBu);
  std::uint32_t ramp[4];
  for (std::uint32_t i = 0; i < 4; ++i) ramp[i] = ((4 * i) << 24) | ((4 * i + 1) << 16) | ((4 * i + 2) << 8) | (4 * i + 3);
  EXPECT_EQ(crc32Words(ramp, 16), 0xA97AFF4Du);
  const LowCmdImage zero;
  EXPECT_EQ(crcOf(zero), 0xFE172F9Fu);  // 1000 zero bytes
  EXPECT_THROW(crc32Words(digits, 7), std::invalid_argument);
}

// The same patterned messages through Unitree's own Python SDK (scripts/hw_crc_vectors.py): its struct format and its CRC
// library are independent of this code. Every field has its own value, so a misplaced one would change the checksum.
TEST(HwWire, ChecksumAndLayoutMatchUnitreesPythonSdk) {
  LowCmdImage c;
  c.mode_machine = 4;
  LowStateImage s;
  s.version = {3, 5};
  s.mode_machine = 4;
  s.tick = 123456;
  s.imu.quaternion = {0.5f, -0.5f, 0.5f, 0.5f};
  s.imu.gyroscope = {0.1f, 0.2f, 0.3f};
  s.imu.accelerometer = {1.0f, 2.0f, 9.81f};
  s.imu.rpy = {0.4f, 0.5f, 0.6f};
  s.imu.temperature = 37;
  auto f = [](double x) { return static_cast<float>(x); };
  for (int i = 0; i < kSlots; ++i) {
    const auto k = static_cast<std::size_t>(i);
    const auto n = static_cast<std::uint32_t>(i);
    auto& m = c.motor[k];
    m.mode = static_cast<std::uint8_t>(i % 2);
    m.q = f(0.01 * i);
    m.dq = f(-0.02 * i);
    m.tau = f(0.5 * i);
    m.kp = f(10.0 + i);
    m.kd = f(0.1 * i);
    m.reserve = 1000 + n;
    auto& x = s.motor[k];
    x.mode = static_cast<std::uint8_t>(i % 3);
    x.q = f(0.01 * i);
    x.dq = f(-0.02 * i);
    x.ddq = f(0.03 * i);
    x.tau_est = f(0.5 * i);
    x.temperature = {static_cast<std::int16_t>(20 + i), static_cast<std::int16_t>(-i)};
    x.vol = f(48.0 + i);
    x.sensor = {n, 2 * n};
    x.motorstate = n * n;
    x.reserve = {n, n + 1, n + 2, n + 3};
  }
  for (std::uint32_t k = 0; k < 4; ++k) {
    c.reserve[k] = 7 * k + 1;
    s.reserve[k] = 11 * k;
  }
  for (std::size_t k = 0; k < 40; ++k) s.wireless_remote[k] = static_cast<std::uint8_t>(k);
  EXPECT_EQ(crcOf(c), 0x252C12E5u);
  EXPECT_EQ(crcOf(s), 0x27404BEBu);
}

TEST(HwWire, SlotsFollowTheJointNames) {
  const auto s = slotsOf(robot().jointNames());
  EXPECT_EQ(std::set<int>(s.begin(), s.end()).size(), 23u);
  for (int absent : {13, 14, 20, 21, 27, 28}) EXPECT_EQ(std::count(s.begin(), s.end(), absent), 0);
  EXPECT_EQ(slotOf("left_knee_joint"), 3);
  EXPECT_EQ(slotOf("right_ankle_roll_joint"), 11);
  EXPECT_EQ(slotOf("waist_roll_joint"), -1);
  EXPECT_THROW(slotsOf({"left_knee_joint", "left_knee_joint"}), std::invalid_argument);
}

TEST(HwState, DecodesByNameAndReportsTheReceiveTime) {
  StateReceiver r = receiver();
  common::RobotObservation obs;
  LowStateImage s = standing();
  for (int i = 0; i < 23; ++i) {  // a distinct value per slot
    auto& m = s.motor[static_cast<std::size_t>(r.slots()[static_cast<std::size_t>(i)])];
    m.dq = 0.01f * static_cast<float>(r.slots()[static_cast<std::size_t>(i)]);
    m.tau_est = -0.1f * static_cast<float>(r.slots()[static_cast<std::size_t>(i)]);
  }
  s.imu.quaternion = {0.5f, 0.5f, 0.5f, 0.5f};
  s.imu.gyroscope = {0.1f, -0.2f, 0.3f};
  s.crc = crcOf(s);
  ASSERT_EQ(r.receive(s, 123 * kMs, obs), 0u);
  EXPECT_EQ(obs.t_ns, 123 * kMs);
  EXPECT_EQ(obs.seq, 1u);
  for (int i = 0; i < 23; ++i) {
    EXPECT_NEAR(obs.joints.dq(i), 0.01 * slotOf(robot().jointNames()[static_cast<std::size_t>(i)]), 1e-7);
    EXPECT_NEAR(obs.joints.tau(i), -0.1 * slotOf(robot().jointNames()[static_cast<std::size_t>(i)]), 1e-6);
  }
  EXPECT_NEAR((obs.imu.quat_wxyz - Eigen::Vector4d(0.5, 0.5, 0.5, 0.5)).norm(), 0.0, 1e-7);
  EXPECT_NEAR(obs.imu.gyro(1), -0.2, 1e-7);
}

// Every reason to refuse a state is seen, alone, and a refused state leaves the observation untouched.
TEST(HwState, RefusesWhatItCannotTrust) {
  struct Case {
    std::uint32_t expected;
    std::function<void(LowStateImage&)> change;
    bool checksum = true;
  };
  const std::vector<Case> cases{
      {kStateCrc, [](LowStateImage& s) { s.motor[3].q += 0.001f; }, false},
      {kStateNonFinite, [](LowStateImage& s) { s.motor[3].dq = std::numeric_limits<float>::quiet_NaN(); }},
      {kStateNonFinite, [](LowStateImage& s) { s.imu.accelerometer[1] = std::numeric_limits<float>::infinity(); }},
      {kStateQuaternion, [](LowStateImage& s) { s.imu.quaternion = {0, 0, 0, 0}; }},
      {kStateModeMachine, [](LowStateImage& s) { s.mode_machine = kModeMachine23DofOld; }},
      {kStateModePr, [](LowStateImage& s) { s.mode_pr = 1; }},
      {kStateJointRange, [](LowStateImage& s) { s.motor[3].q = -1.5f; }}};
  for (const Case& c : cases) {
    StateReceiver r = receiver();
    common::RobotObservation obs;
    ASSERT_EQ(r.receive(standing(1), kMs, obs), 0u);
    LowStateImage s = standing(2);
    c.change(s);
    if (c.checksum) s.crc = crcOf(s);
    EXPECT_EQ(r.receive(s, 3 * kMs, obs), c.expected) << describeStateFaults(c.expected);
    EXPECT_EQ(obs.seq, 1u);
    EXPECT_EQ(obs.t_ns, kMs);
  }
  // Reported but not refused: a motor fault code; motion on a slot a 23-DoF robot does not have.
  StateReceiver r = receiver();
  common::RobotObservation obs;
  LowStateImage s = standing(1);
  s.motor[0].motorstate = 7;
  s.motor[13].q = 0.2f;
  s.crc = crcOf(s);
  EXPECT_EQ(r.receive(s, kMs, obs), static_cast<std::uint32_t>(kStateMotorFault | kStateUnusedSlot));
  EXPECT_EQ(obs.seq, 1u);
}

// Ticks of an unknown unit: the rate is measured; repeats are refused; gaps are counted; the 32-bit wrap is an ordinary step.
TEST(HwState, StreamTimingFromTicksOfUnknownUnit) {
  StateReceiver r = receiver();
  common::RobotObservation obs;
  std::uint32_t tick = std::numeric_limits<std::uint32_t>::max() - 300;  // wraps during the run
  std::int64_t t = 0;
  for (int i = 0; i < 400; ++i, tick += 2, t += 2 * kMs) ASSERT_EQ(r.receive(standing(tick), t, obs), 0u) << i;
  EXPECT_NEAR(r.timing().ticks_per_second, 1000.0, 1.0);
  EXPECT_NEAR(r.timing().mean_interval_ms, 2.0, 1e-9);
  EXPECT_EQ(r.receive(standing(tick - 2), t, obs), static_cast<std::uint32_t>(kStateRepeated));
  EXPECT_EQ(r.receive(standing(tick + 6), t + 2 * kMs, obs), static_cast<std::uint32_t>(kStateTickJump));  // three messages lost
  EXPECT_EQ(r.timing().skipped_ticks, 3);
  EXPECT_EQ(r.timing().used, 401);
}

TEST(HwCertifier, PassesAPlausibleHoldAndOnlyWhenArmed) {
  CommandCertifier c(envelope());
  const LowStateImage s = standing();
  LowCmdImage cmd = hold(s);
  Certificate r = certifyAt(c, cmd, kMs);  // never armed, no state
  EXPECT_FALSE(r.passed);
  EXPECT_EQ(r.faults, static_cast<std::uint32_t>(kCmdNotArmed | kCmdStateStale));
  EXPECT_TRUE(CommandCertifier::isDamping(cmd));
  EXPECT_EQ(crcOf(cmd), cmd.crc);
  EXPECT_FALSE(c.arm(2 * kMs));  // no state yet
  c.observe(s, 2 * kMs);
  ASSERT_TRUE(c.arm(3 * kMs));
  cmd = hold(s);
  const LowCmdImage sent = cmd;
  r = certifyAt(c, cmd, 4 * kMs);
  EXPECT_TRUE(r.passed) << describeCommandFaults(r.faults);
  EXPECT_EQ(std::memcmp(&cmd, &sent, sizeof cmd), 0);  // unchanged, byte for byte
  // Damping never needs arming or a state. A limp command (all gains and torques zero) is not damping.
  CommandCertifier d(envelope());
  LowCmdImage damp = d.dampingCommand();
  EXPECT_TRUE(certifyAt(d, damp, kMs).passed);
  LowCmdImage limp = hold(s, 0.0f, 0.0f);
  EXPECT_EQ(certifyAt(d, limp, 2 * kMs).faults, static_cast<std::uint32_t>(kCmdNotArmed | kCmdStateStale));
  EXPECT_TRUE(CommandCertifier::isDamping(limp));  // replaced
  EXPECT_GT(limp.motor[3].kd, 0.0f);
}

// Each way a command can be wrong, alone. It is replaced by damping, the fault is latched, and the certifier stays disarmed
// for the good commands that follow until it is armed again.
TEST(HwCertifier, EveryFaultBecomesDampingAndLatches) {
  struct Case {
    std::uint32_t expected;
    std::function<void(LowCmdImage&)> change;
    bool checksum = true;
  };
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<Case> cases{
      {kCmdCrc, [](LowCmdImage& c) { c.motor[0].q += 1e-3f; }, false},
      {kCmdHeader, [](LowCmdImage& c) { c.mode_machine = 5; }},
      {kCmdHeader, [](LowCmdImage& c) { c.mode_pr = 1; }},
      {kCmdNonFinite, [nan](LowCmdImage& c) { c.motor[9].tau = nan; }},
      {kCmdSlot, [](LowCmdImage& c) { c.motor[13].mode = 1; }},          // the 29-DoF robot's waist roll
      {kCmdSlot, [](LowCmdImage& c) { c.motor[4].mode = 0; }},
      {kCmdReserved, [](LowCmdImage& c) { c.pad[1] = 1; }},              // not transmitted: would break the checksum
      {kCmdReserved, [](LowCmdImage& c) { c.motor[7].pad[0] = 1; }},
      {kCmdReserved, [](LowCmdImage& c) { c.motor[30].reserve = 1; }},
      {kCmdReserved, [](LowCmdImage& c) { c.reserve[2] = 1; }},
      {kCmdPosition | kCmdTorque, [](LowCmdImage& c) { c.motor[3].q = -2.0f; }},
      {kCmdVelocity, [](LowCmdImage& c) { c.motor[3].dq = 100.0f; c.motor[3].kd = 0.0f; }},
      {kCmdGain, [](LowCmdImage& c) { c.motor[3].kp = 500.0f; }},
      {kCmdGain, [](LowCmdImage& c) { c.motor[3].kd = -1.0f; }},
      {kCmdFeedforward | kCmdTorque, [](LowCmdImage& c) { c.motor[4].tau = 60.0f; }},
      {kCmdTorque, [](LowCmdImage& c) { c.motor[4].kp = 100.0f; c.motor[4].q = 0.4f; }}};  // in range, gains allowed, torque not
  for (const Case& k : cases) {
    CommandCertifier c(envelope());
    const LowStateImage s = standing();
    c.observe(s, 0);
    ASSERT_TRUE(c.arm(kMs));
    LowCmdImage cmd = hold(s);
    k.change(cmd);
    if (k.checksum) cmd.crc = crcOf(cmd);
    const Certificate r = certifyAt(c, cmd, 2 * kMs);
    EXPECT_EQ(r.faults, k.expected) << describeCommandFaults(r.faults) << " instead of " << describeCommandFaults(k.expected);
    EXPECT_TRUE(CommandCertifier::isDamping(cmd));
    EXPECT_EQ(crcOf(cmd), cmd.crc);
    EXPECT_FALSE(c.armed());
    cmd = hold(s);
    EXPECT_EQ(certifyAt(c, cmd, 4 * kMs).faults, static_cast<std::uint32_t>(kCmdNotArmed));
    EXPECT_NE(c.latchedFaults() & k.expected, 0u);
    ASSERT_TRUE(c.arm(5 * kMs));
    cmd = hold(s);
    EXPECT_TRUE(certifyAt(c, cmd, 6 * kMs).passed);
  }
}

TEST(HwCertifier, StaleStateTiltTimingAndTorqueSteps) {
  auto armed = [](CommandCertifier& c, const LowStateImage& s) {
    c.observe(s, 0);
    ASSERT_TRUE(c.arm(kMs));
  };
  const LowStateImage s = standing();
  {  // the state is 11 ms old
    CommandCertifier c(envelope());
    armed(c, s);
    LowCmdImage cmd = hold(s);
    EXPECT_EQ(certifyAt(c, cmd, 11 * kMs).faults, static_cast<std::uint32_t>(kCmdStateStale));
  }
  {  // a state stream that repeats one message ages like one that stopped, however often it arrives
    CommandCertifier c(envelope());
    armed(c, s);
    for (int ms = 1; ms <= 10; ++ms) {
      EXPECT_FALSE(c.observe(s, ms * kMs));
      LowCmdImage cmd = hold(s);
      ASSERT_TRUE(certifyAt(c, cmd, ms * kMs).passed) << ms;
    }
    EXPECT_FALSE(c.observe(s, 11 * kMs));
    LowCmdImage cmd = hold(s);
    EXPECT_EQ(certifyAt(c, cmd, 11 * kMs).faults, static_cast<std::uint32_t>(kCmdStateStale));
    EXPECT_FALSE(c.arm(12 * kMs));
  }
  {  // the robot restarts: its tick goes back. Refused while armed; a new stream once disarmed, which must be armed again.
    CommandCertifier c(envelope());
    armed(c, s);
    EXPECT_FALSE(c.observe(standing(5), 2 * kMs));
    c.disarm();
    EXPECT_TRUE(c.observe(standing(6), 3 * kMs));
    EXPECT_FALSE(c.armed());
    EXPECT_TRUE(c.arm(4 * kMs));
  }
  {  // a state of another robot revision, or with a wrong checksum, does not renew the age
    CommandCertifier c(envelope());
    armed(c, s);
    LowStateImage other = standing(2000);
    other.mode_machine = kModeMachine23DofOld;
    other.crc = crcOf(other);
    EXPECT_FALSE(c.observe(other, 9 * kMs));
    other = standing(2000);
    other.motor[2].q += 0.1f;
    EXPECT_FALSE(c.observe(other, 9 * kMs));
  }
  {  // a dead control thread: its last command is sent again and again, with perfect timing and fresh states
    CommandCertifier c(envelope());
    armed(c, s);
    LowCmdImage cmd = hold(s);
    const CommandStamp stamp{1, 2 * kMs};
    ASSERT_TRUE(c.certify(cmd, stamp, 2 * kMs).passed);
    c.observe(standing(2000), 4 * kMs);
    cmd = hold(s);
    EXPECT_EQ(c.certify(cmd, stamp, 4 * kMs).faults, static_cast<std::uint32_t>(kCmdStale));
    EXPECT_FALSE(c.armed());
  }
  {  // a command that waited 11 ms between the controller and the wire
    CommandCertifier c(envelope());
    armed(c, s);
    c.observe(standing(2000), 12 * kMs);
    LowCmdImage cmd = hold(s);
    EXPECT_EQ(c.certify(cmd, {1, 2 * kMs}, 13 * kMs).faults, static_cast<std::uint32_t>(kCmdStale));
  }
  {  // commands 25 ms apart, with fresh states
    CommandCertifier c(envelope());
    armed(c, s);
    LowCmdImage cmd = hold(s);
    ASSERT_TRUE(certifyAt(c, cmd, 2 * kMs).passed);
    c.observe(standing(2000), 26 * kMs);
    cmd = hold(s);
    EXPECT_EQ(certifyAt(c, cmd, 27 * kMs).faults, static_cast<std::uint32_t>(kCmdStale));
  }
  {  // a motor reports a fault code: damping, and no arming while it lasts
    CommandCertifier c(envelope());
    armed(c, s);
    LowStateImage f = standing(2000);
    f.motor[4].motorstate = 3;
    f.crc = crcOf(f);
    EXPECT_TRUE(c.observe(f, 2 * kMs));
    LowCmdImage cmd = hold(s);
    EXPECT_EQ(certifyAt(c, cmd, 3 * kMs).faults, static_cast<std::uint32_t>(kCmdRobotFault));
    EXPECT_FALSE(c.arm(4 * kMs));
    f = standing(2001);
    f.motor[13].motorstate = 3;  // a slot this robot does not have
    f.crc = crcOf(f);
    EXPECT_TRUE(c.observe(f, 5 * kMs));
    EXPECT_TRUE(c.arm(6 * kMs));
  }
  {  // 35 degrees of tilt
    CommandCertifier c(envelope());
    armed(c, s);
    LowStateImage t = standing(2000);
    t.imu.quaternion = {static_cast<float>(std::cos(0.305)), static_cast<float>(std::sin(0.305)), 0, 0};
    t.crc = crcOf(t);
    c.observe(t, 2 * kMs);
    LowCmdImage cmd = hold(s);
    EXPECT_EQ(certifyAt(c, cmd, 3 * kMs).faults, static_cast<std::uint32_t>(kCmdTilt));
    EXPECT_FALSE(c.arm(4 * kMs));
  }
  {  // each command inside the envelope, the change between them not
    CommandCertifier c(envelope());
    armed(c, s);
    LowCmdImage cmd = hold(s);
    cmd.motor[3].tau = 50.0f;  // knee envelope: half of 139 N m
    cmd.crc = crcOf(cmd);
    ASSERT_TRUE(certifyAt(c, cmd, 2 * kMs).passed);
    cmd = hold(s);
    cmd.motor[3].tau = -50.0f;
    cmd.crc = crcOf(cmd);
    EXPECT_EQ(certifyAt(c, cmd, 4 * kMs).faults, static_cast<std::uint32_t>(kCmdTorqueStep));
  }
  {  // a state with a wrong checksum is not a state
    CommandCertifier c(envelope());
    LowStateImage bad = s;
    bad.motor[0].q += 0.01f;
    c.observe(bad, 0);
    EXPECT_FALSE(c.arm(kMs));
  }
}

// Property: whatever the bytes, a command that leaves the certifier is inside the envelope. 200 000 corrupted commands, with
// a checksum that is made valid again so that only the content checks can stop them.
TEST(HwCertifier, NothingOutsideTheEnvelopeEverLeaves) {
  std::mt19937 rng(3);
  const CertifierSettings e = envelope();
  const LowStateImage s = standing();
  const auto slots = slotsOf(robot().jointNames());
  long passed = 0;
  for (int t = 0; t < 200000; ++t) {
    CommandCertifier c(e);
    c.observe(s, 0);
    ASSERT_TRUE(c.arm(kMs));
    LowCmdImage cmd = hold(s, 20.0f);
    const int flips = 1 + static_cast<int>(rng() % 3);
    for (int k = 0; k < flips; ++k) reinterpret_cast<unsigned char*>(&cmd)[rng() % offsetof(LowCmdImage, crc)] ^= static_cast<unsigned char>(1u << (rng() % 8));
    cmd.crc = crcOf(cmd);
    const bool ok = certifyAt(c, cmd, 2 * kMs).passed;
    passed += ok;
    ASSERT_EQ(crcOf(cmd), cmd.crc);
    for (std::size_t i = 0; i < kSlots; ++i) {
      const auto& m = cmd.motor[i];
      const auto& l = e.limits[i];
      if (!l.used) {
        ASSERT_TRUE(m.mode == 0 && m.q == 0 && m.kp == 0 && m.kd == 0 && m.tau == 0 && m.dq == 0);
        continue;
      }
      const double tau = static_cast<double>(m.tau) + static_cast<double>(m.kp) * static_cast<double>(m.q - s.motor[i].q) + static_cast<double>(m.kd) * static_cast<double>(m.dq);
      ASSERT_TRUE(std::abs(tau) <= static_cast<double>(l.tau_max) * (1 + 1e-6)) << "slot " << i;
      ASSERT_TRUE(m.kp >= 0 && m.kp <= l.kp_max && m.kd >= 0 && m.kd <= l.kd_max);
    }
    for (const auto& m : cmd.motor) ASSERT_TRUE(m.pad[0] == 0 && m.pad[1] == 0 && m.pad[2] == 0 && m.reserve == 0);
  }
  std::printf("  [certifier] 200000 corrupted commands with valid checksums: %ld harmless ones passed, all others became damping\n", passed);
  EXPECT_GT(passed, 0);
  EXPECT_LT(passed, 200000);
}

// The guided read-only session: which joint moved, and which way.
TEST(HwGuide, NamesTheJointAndTheSign) {
  ASSERT_EQ(jointInstructions().size(), 23u);
  for (std::size_t j = 0; j < 23; ++j) EXPECT_EQ(slotOf(jointInstructions()[j].joint), slotsOf(robot().jointNames())[j]);  // all 23, in slot order
  auto play = [](int joint, double amplitude, double velocity_sign, double disturbance) {
    JointGuide g;
    Eigen::VectorXd q = Eigen::VectorXd::Zero(23), dq = q;
    g.start(q);
    for (int i = 0; i <= 400; ++i) {
      const double phase = M_PI * i / 400.0;
      q(joint) = amplitude * std::sin(phase);
      dq(joint) = velocity_sign * amplitude * std::cos(phase);
      q((joint + 5) % 23) = disturbance * std::sin(phase);
      g.sample(q, dq);
    }
    return g;
  };
  auto r = play(3, 0.4, 1.0, 0.02).finish(3);
  EXPECT_EQ(r.verdict, JointGuide::Verdict::Correct);
  EXPECT_NEAR(r.excursion, 0.4, 1e-3);
  EXPECT_NEAR(r.second, 0.02, 1e-3);
  EXPECT_GT(r.velocity_agrees, 0.97);
  EXPECT_EQ(play(3, -0.4, 1.0, 0.02).finish(3).verdict, JointGuide::Verdict::WrongSign);
  EXPECT_EQ(play(9, 0.4, 1.0, 0.02).finish(3).verdict, JointGuide::Verdict::OtherJoint);
  EXPECT_EQ(play(9, 0.4, 1.0, 0.02).finish(3).moved, 9);
  EXPECT_EQ(play(3, 0.03, 1.0, 0.0).finish(3).verdict, JointGuide::Verdict::NoMotion);
  EXPECT_LT(play(3, 0.4, -1.0, 0.0).finish(3).velocity_agrees, 0.03);  // an inverted velocity is seen too
}
