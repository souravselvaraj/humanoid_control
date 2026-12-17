// When the control loop runs over a link whose states arrive on another computer's clock (M12, D-067).
//
// The robot sends a state every 2 ms of ITS clock. A controller that ticks on its own 2 ms timer drifts through the arrival
// time and then reads some states twice and misses others. Here every tick belongs to a slot of the arrival schedule:
//
//   expected(k) = origin + k * period          origin follows the arrivals slowly (gain per tick)
//   tick k starts on the first state that arrived at or after expected(k) - early and was not used before, as soon as it is there;
//   without one it starts at expected(k) + late on the newest state there is, and the caller's supervisor sees its age.
//
// The slot depends on the schedule, never on when the previous tick happened to run: a late state delays its own tick and no
// other. Slots that have gone by entirely are skipped and counted, never run afterwards: there are no catch-up ticks, and two
// ticks are never closer than period - early - late (less the wake-up delay of the first).
//
// Controller time t is the schedule itself, t(k) = expected(k) - start, on the host's monotonic clock like the observations'
// receive times. So t, the observation time and the supervisor's clock cannot drift apart: |t - now| <= late plus the
// wake-up delay at every tick, whatever the two computers' clock rates are.
//
// That is for a stream with ONE state per period. The physical robot sends about two (measured 2026-12-16: a message every
// 0.950 ms, 1000 usable ones per second, gaps between usable ones up to 2.7 ms). Its arrivals have no fixed place in a 2 ms
// slot; following them, tick starts were 1.0 to 3.1 ms apart (replayed recordings). With follow_arrivals = false the schedule
// is the host's clock alone: tick k starts at expected(k) = start + k * period on the newest state there is, whose age is
// bounded by the stream's gaps. Only if no state has come since the last tick it waits for one, until expected(k) + late: a tick
// right behind a delayed one would compute the same thing again. The two computers' clocks need no agreement.
//
// No clock access, no allocation: all times are arguments.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace hc::hw {

struct TickPacerSettings {
  std::int64_t period_ns = 2000000;
  std::int64_t early_ns = 500000;    // how far before its expected time a state may arrive and still belong to the slot
  std::int64_t late_ns = 1000000;    // how long after the expected time a tick waits for its state
  double gain = 0.02;                // share of the arrival error the schedule takes over per tick (time constant 0.1 s)
  bool follow_arrivals = true;       // false: the host's clock alone (a stream with more than one state per period)
};

// Which schedule a stream allows, from its usable states per second (those whose tick advanced and that passed every check).
enum class Pacing { Refuse, FollowArrivals, OwnClock };
inline Pacing choosePacing(double usable_per_second, std::int64_t period_ns = 2000000) {
  const double per_period = usable_per_second * 1e-9 * static_cast<double>(period_ns);
  if (std::abs(per_period - 1.0) <= 0.02) return Pacing::FollowArrivals;
  if (per_period >= 1.8) return Pacing::OwnClock;  // a state is never much older than one period (robot: 2.0)
  return Pacing::Refuse;                           // in between, some periods have no state and others two
}

class TickPacer {
 public:
  struct Tick {
    long k = 0;             // slot number; t(k)
    double t = 0.0;         // controller time [s] since the first tick's slot
    long skipped = 0;       // slots without a tick immediately before this one
    bool on_time = false;   // a state of this slot triggered it (false: ran on an older state after waiting)
    double behind_ms = 0;   // start of the tick minus the slot's expected time
  };
  explicit TickPacer(TickPacerSettings s = {}) : s_(s) {
    if (s.period_ns <= 0 || s.early_ns < 0 || s.late_ns <= 0 || s.early_ns + s.late_ns >= s.period_ns || !(s.gain > 0.0 && s.gain < 1.0))
      throw std::invalid_argument("TickPacer: slots must not overlap (early + late < period), gain in (0, 1)");
  }
  // The schedule starts with a state that arrived at arrival_ns; the next tick is slot 0, one period later.
  void start(std::int64_t arrival_ns) {
    origin_ = start_ = arrival_ns + s_.period_ns;
    used_ = arrival_ns;
    remainder_ = 0.0;
    k_ = -1;
  }
  // For the next tick: states received at or after acceptFrom() belong to it; wait for one until waitUntil().
  // Never a state that a tick has used already (it may have arrived early for the next slot while its tick started late).
  std::int64_t acceptFrom() const { return s_.follow_arrivals ? std::max(expected(k_ + 1) - s_.early_ns, used_ + 1) : used_ + 1; }
  std::int64_t waitUntil() const { return expected(k_ + 1) + s_.late_ns; }
  // Sleep until then before looking for a state; following the arrivals, the first acceptable one starts the tick at once.
  std::int64_t notBefore() const { return s_.follow_arrivals ? acceptFrom() : expected(k_ + 1); }
  // When the next tick starts, given the arrival time of the first state received at or after acceptFrom() (any value after
  // waitUntil() if there is none): what g1_dds_control does with a clock (sleep until notBefore(), then wait for such a state
  // until waitUntil()), for offline replays and tests. Wake-up delays are the caller's.
  std::int64_t startTime(std::int64_t first_acceptable_arrival) const { return std::max(notBefore(), std::min(first_acceptable_arrival, waitUntil())); }
  // The wait is over at now_ns. arrival_ns: receive time of the newest state; new_state: it was not used by an earlier tick.
  Tick begin(std::int64_t now_ns, std::int64_t arrival_ns, bool new_state) {
    Tick r;
    const std::int64_t accept = acceptFrom();
    r.on_time = new_state && arrival_ns >= accept;
    r.skipped = std::max<std::int64_t>(0, (now_ns - expected(k_ + 1)) / s_.period_ns);
    k_ += 1 + static_cast<long>(r.skipped);
    r.k = k_;
    r.t = 1e-9 * static_cast<double>(expected(k_) - start_);
    r.behind_ms = 1e-6 * static_cast<double>(now_ns - expected(k_));
    if (new_state) used_ = arrival_ns;
    if (new_state && s_.follow_arrivals) {  // follow the arrivals: the error against the nearest slot, so that a lost or late state does not count
      double e = static_cast<double>(arrival_ns - expected(k_));
      const double p = static_cast<double>(s_.period_ns);
      e -= p * std::round(e / p);
      remainder_ += s_.gain * e;  // whole nanoseconds move the schedule, the rest is kept
      const double whole = std::trunc(remainder_);
      origin_ += static_cast<std::int64_t>(whole);
      remainder_ -= whole;
    }
    return r;
  }
  const TickPacerSettings& settings() const { return s_; }

 private:
  std::int64_t expected(long k) const { return origin_ + static_cast<std::int64_t>(k) * s_.period_ns; }
  TickPacerSettings s_;
  std::int64_t origin_ = 0, start_ = 0, used_ = 0;
  double remainder_ = 0.0;
  long k_ = -1;
};

}  // namespace hc::hw
