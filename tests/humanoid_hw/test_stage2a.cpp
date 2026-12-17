// Stage 2a, damping only (D-073): the command check and the session's state table, without DDS or a clock.
#include "humanoid_hw/damping_session.hpp"
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_model/robot_model.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

using namespace hc;
using hw::DampingEnd;
using hw::DampingPhase;

namespace {
constexpr std::int64_t kMs = 1000000;
const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf");
  return r;
}
hw::DampingSettings settings() {
  hw::DampingSettings s;
  for (const auto& j : robot().jointNames()) {
    const auto k = static_cast<std::size_t>(hw::slotOf(j));
    s.used[k] = true;
    s.kd[k] = j.find("knee") != std::string::npos ? 2.0f : 1.0f;
  }
  s.duration_s = 1.0;
  return s;
}
hw::DampingInputs good(std::int64_t now) {
  hw::DampingInputs in;
  in.now_ns = now;
  in.have_state = true;
  in.state_ns = now - kMs;
  in.usable_rate = 1000.0;
  in.foreign_writers = 0;
  in.mode_released = 1;
  return in;
}
// Runs the session at 2 ms from t = 0 with inputs from `at`; returns the number of commands it wanted sent.
template <class F>
long run(hw::DampingSession& s, double seconds, F at) {
  long sent = 0;
  for (std::int64_t t = 0; t <= static_cast<std::int64_t>(1e9 * seconds); t += 2 * kMs) sent += s.tick(at(t));
  return sent;
}
}  // namespace

TEST(Stage2aCommand, OnlyPureDampingWithinTheConfiguredGainsPasses) {
  const hw::DampingSettings s = settings();
  const hw::LowCmdImage ok = hw::dampingImage(s);
  EXPECT_EQ(hw::dampingFaults(ok, s), 0u);
  const auto knee = static_cast<std::size_t>(hw::slotOf("left_knee_joint"));
  auto with = [&](auto change) {
    hw::LowCmdImage c = ok;
    change(c);
    c.crc = hw::crcOf(c);
    return hw::dampingFaults(c, s);
  };
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[knee].kp = 0.1f; }), hw::kDampStiffness);
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[knee].tau = -0.01f; }), hw::kDampTorque);
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[knee].dq = 0.2f; }), hw::kDampVelocity);
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[knee].kd = 2.01f; }), hw::kDampGain);   // above its configured 2
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[knee].kd = 0.0f; }), hw::kDampGain);    // zero is not damping: it lets the leg drop
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[knee].kd = -1.0f; }), hw::kDampGain);
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[knee].mode = 0; }), hw::kDampMode);
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[13].kd = 1.0f; }), hw::kDampUnusedSlot);  // a 29-DoF slot
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.mode_machine = 5; }), hw::kDampHeader);
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.mode_pr = 1; }), hw::kDampHeader);
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.reserve[2] = 1; }), hw::kDampReserved);
  EXPECT_NE(with([&](hw::LowCmdImage& c) { c.motor[knee].kd = std::nanf(""); }) & hw::kDampNonFinite, 0u);
  hw::LowCmdImage bad_crc = ok;
  bad_crc.crc ^= 1u;
  EXPECT_EQ(hw::dampingFaults(bad_crc, s), hw::kDampCrc);
  // q is unused with kp = 0 and may hold anything finite.
  EXPECT_EQ(with([&](hw::LowCmdImage& c) { c.motor[knee].q = 1.0f; }), 0u);
}

TEST(Stage2aSettings, GainsAndDurationAreBounded) {
  const auto dir = std::filesystem::temp_directory_path() / ("hc_stage2a_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()));
  std::filesystem::create_directories(dir);
  auto write = [&](double kd_knee, double duration, bool all = true) {
    std::ofstream f(dir / "s.conf");
    f << "[stage2a]\nduration = " << duration << "\n";
    for (const auto& j : robot().jointNames())
      if (all || j != "right_wrist_roll_joint") f << "kd_" << j << " = " << (j == "left_knee_joint" ? kd_knee : 1.0) << "\n";
    return (dir / "s.conf").string();
  };
  EXPECT_NO_THROW(hw::loadDampingSettings(write(3.0, 120.0), robot().jointNames()));
  EXPECT_THROW(hw::loadDampingSettings(write(3.01, 30.0), robot().jointNames()), std::invalid_argument);  // above Unitree's 3
  EXPECT_THROW(hw::loadDampingSettings(write(0.0, 30.0), robot().jointNames()), std::invalid_argument);
  EXPECT_THROW(hw::loadDampingSettings(write(1.0, 121.0), robot().jointNames()), std::invalid_argument);
  EXPECT_THROW(hw::loadDampingSettings(write(1.0, 0.0), robot().jointNames()), std::invalid_argument);
  EXPECT_ANY_THROW(hw::loadDampingSettings(write(1.0, 30.0, false), robot().jointNames()));  // every joint named, no default
  std::filesystem::remove_all(dir);
}

// The normal course: waiting, ready after the settling time, active only after confirmation, silence at the time bound.
TEST(Stage2aSession, SendsOnlyBetweenConfirmationAndTheEnd) {
  hw::DampingSession s(settings());
  const std::int64_t confirm = 3000 * kMs;
  long early = 0, total = 0;
  for (std::int64_t t = 0; t <= 6000 * kMs; t += 2 * kMs) {
    hw::DampingInputs in = good(t);
    in.confirmed = t >= confirm;
    const bool send = s.tick(in);
    total += send;
    if (send && t < confirm) ++early;
    if (t == 1990 * kMs) {
      EXPECT_EQ(s.phase(), DampingPhase::Waiting);
    }
    if (t == 2000 * kMs) {
      EXPECT_EQ(s.phase(), DampingPhase::Ready);
    }
  }
  EXPECT_EQ(early, 0);
  EXPECT_EQ(total, 500);  // 1 s at 2 ms, the bound included at its start and excluded at its end
  EXPECT_EQ(s.phase(), DampingPhase::Ended);
  EXPECT_EQ(s.end(), DampingEnd::Time);
}

// Every condition of Ready, one at a time: before confirmation it refuses, while active it falls silent, and then never sends again.
TEST(Stage2aSession, EveryFaultEndsInSilence) {
  struct Case {
    const char* name;
    void (*spoil)(hw::DampingInputs&);
  };
  const Case cases[] = {
      {"no state", [](hw::DampingInputs& in) { in.have_state = false; }},
      {"rejected message", [](hw::DampingInputs& in) { in.state_faults = hw::kStateCrc; }},
      {"revision", [](hw::DampingInputs& in) { in.state_faults = hw::kStateModeMachine; }},
      {"ankle mode", [](hw::DampingInputs& in) { in.state_faults = hw::kStateModePr; }},
      {"frozen", [](hw::DampingInputs& in) { in.state_faults = hw::kStateRepeated, in.state_ns = in.now_ns - 11 * kMs; }},
      {"motor fault", [](hw::DampingInputs& in) { in.state_faults = hw::kStateMotorFault; }},
      {"unused slot moving", [](hw::DampingInputs& in) { in.state_faults = hw::kStateUnusedSlot; }},
      {"stale", [](hw::DampingInputs& in) { in.state_ns = in.now_ns - 11 * kMs; }},
      {"rate", [](hw::DampingInputs& in) { in.usable_rate = 600.0; }},
      {"writers unknown", [](hw::DampingInputs& in) { in.foreign_writers = -1; }},
      {"another writer", [](hw::DampingInputs& in) { in.foreign_writers = 1; }},
      {"foreign traffic", [](hw::DampingInputs& in) { in.foreign_traffic = true; }},
      {"mode unknown", [](hw::DampingInputs& in) { in.mode_released = -1; }},
      {"mode active", [](hw::DampingInputs& in) { in.mode_released = 0; }},
  };
  for (const Case& c : cases) {
    // never ok: refused after the waiting time, nothing sent
    hw::DampingSession never(settings());
    EXPECT_EQ(run(never, 25.0, [&](std::int64_t t) { hw::DampingInputs in = good(t); c.spoil(in); in.confirmed = true; return in; }), 0) << c.name;
    EXPECT_EQ(never.end(), DampingEnd::Refused) << c.name;
    // spoiled while ready: refused
    hw::DampingSession ready(settings());
    EXPECT_EQ(run(ready, 4.0, [&](std::int64_t t) { hw::DampingInputs in = good(t); if (t >= 2500 * kMs) c.spoil(in); return in; }), 0) << c.name;
    EXPECT_EQ(ready.end(), DampingEnd::Refused) << c.name;
    // spoiled while active, for one tick only: silence from that tick on, for good
    hw::DampingSession active(settings());
    long after = 0;
    for (std::int64_t t = 0; t <= 4000 * kMs; t += 2 * kMs) {
      hw::DampingInputs in = good(t);
      in.confirmed = t >= 2100 * kMs;
      if (t == 2400 * kMs) c.spoil(in);
      if (active.tick(in) && t >= 2400 * kMs) ++after;
    }
    EXPECT_EQ(after, 0) << c.name;
    EXPECT_EQ(active.end(), DampingEnd::Aborted) << c.name;
  }
}

// The physical robot repeats a tick in every twentieth message, with new data (D-071): that alone must not stop anything.
TEST(Stage2aSession, ARepeatedTickIsNotAFault) {
  hw::DampingSession s(settings());
  EXPECT_EQ(run(s, 2.5, [](std::int64_t t) { hw::DampingInputs in = good(t); in.confirmed = t >= 2100 * kMs; if ((t / (2 * kMs)) % 10 == 0) in.state_faults = hw::kStateRepeated; return in; }), 201);  // 2.100 to 2.500 s, both included
  EXPECT_EQ(s.phase(), DampingPhase::Active);
}

TEST(Stage2aSession, SignalsDelaysAndConfirmationTiming) {
  // a signal while active
  hw::DampingSession a(settings());
  EXPECT_EQ(run(a, 3.0, [](std::int64_t t) { hw::DampingInputs in = good(t); in.confirmed = t >= 2100 * kMs; in.signal = t >= 2500 * kMs; return in; }), 200);
  EXPECT_EQ(a.end(), DampingEnd::Stopped);
  // a signal before confirmation
  hw::DampingSession b(settings());
  EXPECT_EQ(run(b, 3.0, [](std::int64_t t) { hw::DampingInputs in = good(t); in.signal = t >= 1000 * kMs; in.confirmed = t >= 2100 * kMs; return in; }), 0);
  EXPECT_EQ(b.end(), DampingEnd::Stopped);
  // the program itself is late by 30 ms (descheduled): no catch-up, silence
  hw::DampingSession c(settings());
  long sent = 0;
  std::int64_t t = 0;
  for (; t <= 2600 * kMs; t += 2 * kMs) {
    hw::DampingInputs in = good(t);
    in.confirmed = t >= 2100 * kMs;
    sent += c.tick(in);
  }
  t += 30 * kMs;
  for (int i = 0; i < 100; ++i, t += 2 * kMs) sent += c.tick(good(t));
  EXPECT_EQ(sent, 251);
  EXPECT_EQ(c.end(), DampingEnd::Aborted);
  // no confirmation within its time: refused, nothing sent
  hw::DampingSettings quick = settings();
  quick.confirm_s = 1.0;
  hw::DampingSession e(quick);
  EXPECT_EQ(run(e, 4.0, [](std::int64_t u) { return good(u); }), 0);
  EXPECT_EQ(e.end(), DampingEnd::Refused);
  EXPECT_STREQ(e.reason(), "no confirmation");
  // a confirmation before the conditions have settled does not count early
  hw::DampingSession d(settings());
  long early = 0;
  for (std::int64_t u = 0; u <= 2500 * kMs; u += 2 * kMs) {
    hw::DampingInputs in = good(u);
    in.confirmed = true;
    if (d.tick(in) && u < 2000 * kMs) ++early;
  }
  EXPECT_EQ(early, 0);
}
