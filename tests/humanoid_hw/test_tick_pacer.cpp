// The control loop's pacing on synthetic arrivals (M12, D-067): no threads, no clock, so every timing case is exact.
#include "humanoid_hw/tick_pacer.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>

using hc::hw::TickPacer;

namespace {
constexpr std::int64_t kMs = 1000000, kUs = 1000;

// Plays arrivals against the pacer the way the control loop does: wait for an unused state of the slot, at most until
// waitUntil(), plus a wake-up delay; then `work` of computation. Returns everything needed to judge it from outside.
struct Played {
  long ticks = 0, skipped = 0, on_time = 0, without_new = 0, overwritten = 0, lost_slots = 0;
  double max_age_ms = 0, max_abs_t_error_ms = 0, min_gap_ms = 1e9, max_gap_ms = 0, last_t = 0;
  std::int64_t first = 0, last = 0;
  std::vector<double> age_ms;
};
Played play(const std::vector<std::int64_t>& arrivals, const std::vector<std::int64_t>& wake, std::int64_t work = 600 * kUs, std::int64_t stall_at = -1, std::int64_t stall = 0,
            bool follow = true) {
  hc::hw::TickPacerSettings settings;
  settings.follow_arrivals = follow;
  TickPacer p(settings);
  p.start(arrivals[0]);
  Played r;
  std::size_t used = 0;  // index of the newest state used so far
  std::int64_t now = arrivals[0];
  bool stalled = false;
  while (true) {
    const std::int64_t from = p.acceptFrom(), until = p.waitUntil();
    if (until > arrivals.back()) break;
    // the first state of the slot, if it comes in time; otherwise the timeout
    const auto it = std::lower_bound(arrivals.begin(), arrivals.end(), from);
    std::int64_t start = std::max(now, p.startTime(it == arrivals.end() ? until + 1 : *it));
    start += wake[static_cast<std::size_t>(r.ticks) % wake.size()];
    if (!stalled && stall_at >= 0 && start >= stall_at) {
      start += stall;
      stalled = true;
    }
    const auto newest = static_cast<std::size_t>(std::upper_bound(arrivals.begin(), arrivals.end(), start) - arrivals.begin()) - 1;
    const bool fresh = newest > used;
    const TickPacer::Tick t = p.begin(start, arrivals[newest], fresh);
    if (r.ticks > 0) r.min_gap_ms = std::min(r.min_gap_ms, 1e-6 * static_cast<double>(start - r.last));
    if (r.ticks > 0) r.max_gap_ms = std::max(r.max_gap_ms, 1e-6 * static_cast<double>(start - r.last));
    else r.first = start;
    EXPECT_GT(t.t, r.ticks > 0 ? r.last_t : -1.0) << "controller time must advance";
    r.last = start;
    r.last_t = t.t;
    ++r.ticks;
    r.skipped += t.skipped;
    r.on_time += t.on_time;
    if (fresh) r.overwritten += static_cast<long>(newest - used) - 1;
    else ++r.without_new;
    used = newest;
    const double age = 1e-6 * static_cast<double>(start - arrivals[newest]);
    r.age_ms.push_back(age);
    r.max_age_ms = std::max(r.max_age_ms, age);
    // one clock: controller time against host time since the first slot
    r.max_abs_t_error_ms = std::max(r.max_abs_t_error_ms, std::abs(1e3 * t.t - 1e-6 * static_cast<double>(start - (arrivals[0] + 2 * kMs))));
    now = start + work;
  }
  return r;
}
std::vector<std::int64_t> stream(long n, double period_ms = 2.0, double jitter_us = 0.0, unsigned seed = 1) {
  std::mt19937 rng(seed);
  std::exponential_distribution<double> late(1.0);  // a network delays, it does not advance
  std::vector<std::int64_t> a;
  for (long i = 0; i < n; ++i) a.push_back(1000 * kMs + static_cast<std::int64_t>(static_cast<double>(i) * period_ms * 1e6 + 1e3 * jitter_us * late(rng)));
  std::sort(a.begin(), a.end());
  return a;
}
const std::vector<std::int64_t> kWake{60 * kUs, 70 * kUs, 55 * kUs, 120 * kUs};
}  // namespace

TEST(TickPacer, OneTickPerStateOnARegularStream) {
  const Played r = play(stream(5000), kWake);
  EXPECT_GE(r.ticks, 4995);
  EXPECT_EQ(r.skipped + r.without_new + r.overwritten, 0);
  EXPECT_EQ(r.on_time, r.ticks);
  EXPECT_LE(r.max_age_ms, 0.13);
  EXPECT_LE(r.max_abs_t_error_ms, 0.2);
}

// The bug of 2026-12-15: one state 0.9 ms late made the loop refuse the next, punctual one. Now a late state delays its own
// tick only, wherever it falls in its slot or beyond.
TEST(TickPacer, ALateStateCostsNothingElse) {
  for (std::int64_t late_us = 0; late_us <= 1900; late_us += 100) {
    std::vector<std::int64_t> a = stream(400);
    a[200] += late_us * kUs;
    const Played r = play(a, {60 * kUs});
    EXPECT_EQ(r.skipped, 0) << late_us;
    EXPECT_GE(r.ticks, 395) << late_us;
    EXPECT_LE(r.without_new, late_us > 900 ? 1 : 0) << late_us;  // beyond the slot: one tick on the previous state
    EXPECT_LE(r.overwritten, late_us > 900 ? 1 : 0) << late_us;
    EXPECT_GE(r.on_time, r.ticks - 1) << late_us;
    EXPECT_GE(r.min_gap_ms, 0.5) << late_us;  // period - early - late
    EXPECT_LE(r.age_ms.back(), 0.1) << "settled again";
  }
}

TEST(TickPacer, HeavyJitterDoesNotSkipSlots) {
  for (unsigned seed = 1; seed <= 10; ++seed) {
    const Played r = play(stream(20000, 2.0, 150.0, seed), kWake);  // mean 150 us, the largest of 20 000 about 1.5 ms
    EXPECT_EQ(r.skipped, 0);
    EXPECT_GE(r.ticks, 19995);
    EXPECT_LE(r.without_new, 0.003 * 20000);
    EXPECT_LE(r.max_abs_t_error_ms, 1.5);
  }
}

// Two computers' clocks: controller time follows the arrivals, stays on the host's clock and never drifts from it. One hour.
TEST(TickPacer, ClockRatesMayDiffer) {
  for (double ppm : {-300.0, -50.0, 50.0, 300.0}) {
    const long n = 1800000;
    const Played r = play(stream(n, 2.0 * (1.0 + 1e-6 * ppm), 30.0), kWake);
    EXPECT_EQ(r.skipped, 0) << ppm;
    EXPECT_GE(r.ticks, n - 5) << ppm;
    EXPECT_LE(r.without_new + r.overwritten, 2) << ppm;
    EXPECT_LE(r.max_abs_t_error_ms, 1.5) << ppm << ": no accumulated error over an hour";
    EXPECT_NEAR(r.last_t, 1e-9 * static_cast<double>(r.last - r.first), 1e-3) << ppm;
  }
}

// A 30 ms stall of the control thread: the missed slots are skipped, one tick runs on the newest state, then business as usual.
TEST(TickPacer, AStallIsSkippedNotCaughtUp) {
  const std::vector<std::int64_t> a = stream(1000);
  const Played r = play(a, {60 * kUs}, 600 * kUs, a[500], 30 * kMs);
  EXPECT_GE(r.skipped, 14);
  EXPECT_LE(r.skipped, 15);
  EXPECT_EQ(r.ticks + r.skipped, play(a, {60 * kUs}).ticks);
  EXPECT_GE(r.min_gap_ms, 0.6);      // no burst of ticks afterwards
  EXPECT_LE(r.max_age_ms, 2.1);      // and none on an old state
  EXPECT_EQ(r.without_new, 0);
}

// Wake-ups late by anything up to several periods, on a jittering stream: never two ticks on the same state in a row unless the
// slot really had none, and every slot is either ticked or counted as skipped.
TEST(TickPacer, RandomWakeUpDelays) {
  std::mt19937 rng(7);
  for (unsigned seed = 1; seed <= 20; ++seed) {
    std::vector<std::int64_t> wake;
    for (int i = 0; i < 997; ++i) wake.push_back(rng() % 20 == 0 ? static_cast<std::int64_t>(rng() % 5000) * kUs : 60 * kUs);
    std::vector<std::int64_t> a = stream(20000, 2.0, 60.0, seed);
    for (std::int64_t& x : a) x -= static_cast<std::int64_t>(rng() % 400) * kUs;  // early ones too
    std::sort(a.begin(), a.end());
    const Played r = play(a, wake);
    EXPECT_NEAR(static_cast<double>(r.ticks + r.skipped), 20000.0, 5.0);
    EXPECT_LE(r.max_abs_t_error_ms, 6.5);           // the longest delay plus a late slot
    EXPECT_GE(r.ticks + r.overwritten, 19990);      // a state is used once, or overwritten
    EXPECT_LE(r.ticks - r.without_new + r.overwritten, 20000);
  }
}

// States lost or a silent robot: one tick per period on the old state (its age grows and is the supervisor's to judge).
TEST(TickPacer, WithoutStatesItKeepsThePeriod) {
  std::vector<std::int64_t> a = stream(1000);
  a.erase(a.begin() + 300, a.begin() + 305);  // 10 ms without a state
  const Played r = play(a, {60 * kUs});
  EXPECT_EQ(r.skipped, 0);
  EXPECT_EQ(r.without_new, 5);
  EXPECT_NEAR(r.max_age_ms, 11.0, 0.2);
  EXPECT_LE(r.age_ms.back(), 0.1);
}

// States held up and delivered together: the newest counts, the others were overwritten; no extra ticks.
TEST(TickPacer, ABurstGivesOneTick) {
  std::vector<std::int64_t> a = stream(1000);
  for (std::size_t i = 300; i < 304; ++i) a[i] = a[304] - static_cast<std::int64_t>(304 - i) * 10 * kUs;
  const Played r = play(a, {60 * kUs});
  EXPECT_EQ(r.skipped, 0);
  EXPECT_EQ(r.overwritten, 4);
  EXPECT_EQ(r.without_new, 4);
  EXPECT_GE(r.min_gap_ms, 0.5);
}

// A robot that sends at 1 kHz: still 500 ticks per second, every second state.
TEST(TickPacer, TwiceTheRateStillGivesOneTickPerPeriod) {
  const Played r = play(stream(10000, 1.0, 20.0), kWake);
  EXPECT_EQ(r.skipped + r.without_new, 0);
  EXPECT_NEAR(static_cast<double>(r.ticks), 5000.0, 5.0);
}

TEST(TickPacer, RefusesOverlappingSlots) {
  hc::hw::TickPacerSettings s;
  s.early_ns = 1000000;
  EXPECT_THROW(TickPacer{s}, std::invalid_argument);
}

// The physical robot's stream as recorded on 2026-12-16: a message every 0.950 ms with jitter, whose tick is the robot's clock
// in whole milliseconds. A message that repeats a tick is not used (StateReceiver), which leaves gaps of about 1.9 ms.
namespace {
std::vector<std::int64_t> robotStream(long n, unsigned seed, long* messages = nullptr) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> jitter(0.0, 0.08);
  std::vector<std::int64_t> usable;
  long last_tick = -1;
  for (long i = 0; i < n; ++i) {
    const double due = 0.95 * static_cast<double>(i);
    const long tick = static_cast<long>(due);
    const std::int64_t t = 1000 * kMs + static_cast<std::int64_t>(1e6 * (due + jitter(rng)));
    if (tick > last_tick) usable.push_back(t), last_tick = tick;
  }
  if (messages) *messages = n;
  return usable;
}
}  // namespace

TEST(TickPacer, OwnClockOnTheRobotsStream) {
  for (unsigned seed = 1; seed <= 5; ++seed) {
    const std::vector<std::int64_t> a = robotStream(100000, seed);
    EXPECT_NEAR(static_cast<double>(a.size()), 95000.0, 20.0);
    const Played r = play(a, kWake, 600 * kUs, -1, 0, false);
    EXPECT_NEAR(static_cast<double>(r.ticks), 95000.0 / 2.0, 5.0);
    EXPECT_EQ(r.skipped, 0);
    EXPECT_EQ(r.without_new, 0);               // gaps just above 2 ms: the tick waits for the state instead of repeating itself
    EXPECT_LE(r.max_age_ms, 2.3);
    EXPECT_GE(r.min_gap_ms, 1.4);              // evenly spaced but for those few
    EXPECT_LE(r.max_gap_ms, 2.6);
    EXPECT_LE(r.max_abs_t_error_ms, 0.7);
    const Played follow = play(a, kWake);      // what the arrival-following schedule would make of it
    EXPECT_LT(follow.min_gap_ms, 1.5);
    EXPECT_GT(follow.max_gap_ms, 2.5);
  }
}

// A stall on the own clock: missed slots are skipped, none is caught up.
TEST(TickPacer, OwnClockAfterAStall) {
  const std::vector<std::int64_t> a = robotStream(4000, 3);
  const Played r = play(a, {60 * kUs}, 600 * kUs, a[1500], 30 * kMs, false);
  EXPECT_GE(r.skipped, 14);
  EXPECT_LE(r.skipped, 15);
  EXPECT_GE(r.min_gap_ms, 0.6);
  EXPECT_LE(r.max_age_ms, 2.6);
}

// A tick delayed by 1.6 ms on a stream with a gap: the next one does not follow 0.5 ms later on the same state (found in a trial of
// the acceptance scenarios, 2026-12-16).
TEST(TickPacer, OwnClockNeverRepeatsATickRightBehindADelayedOne) {
  for (std::int64_t late = 0; late <= 1900; late += 100)
    for (std::int64_t phase = 0; phase < 2000; phase += 100) {
      std::vector<std::int64_t> a;
      for (int i = 0; i < 400; ++i) a.push_back(1000 * kMs + i * kMs);
      a.erase(std::remove_if(a.begin(), a.end(), [&](std::int64_t x) { return x > 1200 * kMs + phase * kUs && x < 1204 * kMs + phase * kUs; }), a.end());  // 4 ms without a state
      hc::hw::TickPacerSettings settings;
      settings.follow_arrivals = false;
      TickPacer p(settings);
      p.start(a[0]);
      std::int64_t now = a[0], last = 0;
      std::size_t used = 0;
      while (p.waitUntil() < a.back()) {
        const auto it = std::lower_bound(a.begin(), a.end(), p.acceptFrom());
        std::int64_t start = std::max(now, p.startTime(it == a.end() ? p.waitUntil() + 1 : *it)) + 60 * kUs;
        if (start > 1200 * kMs + phase * kUs && start < 1202 * kMs + phase * kUs) start += late * kUs;
        const auto newest = static_cast<std::size_t>(std::upper_bound(a.begin(), a.end(), start) - a.begin()) - 1;
        const bool fresh = newest > used;
        p.begin(start, a[newest], fresh);
        if (last > 0 && !fresh) { EXPECT_GE(start - last, 1 * kMs) << "late " << late << " phase " << phase; }
        used = newest;
        last = start;
        now = start + 400 * kUs;
      }
    }
}

TEST(TickPacer, ScheduleFollowsFromTheUsableRate) {
  using hc::hw::choosePacing;
  using hc::hw::Pacing;
  for (double rate : {492.0, 500.0, 508.0}) EXPECT_EQ(choosePacing(rate), Pacing::FollowArrivals) << rate;
  for (double rate : {900.0, 1000.0, 1052.0, 2000.0}) EXPECT_EQ(choosePacing(rate), Pacing::OwnClock) << rate;
  for (double rate : {0.0, 250.0, 480.0, 520.0, 650.0, 890.0}) EXPECT_EQ(choosePacing(rate), Pacing::Refuse) << rate;
}
