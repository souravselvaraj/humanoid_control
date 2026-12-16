// Shared by the DDS programs (M12): 2 ms pacing on the monotonic clock, percentiles, the marker a simulated robot leaves in
// LowState.reserve.
#pragma once

#include <time.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace hc::apps {

// A simulated robot writes its send time into LowState.reserve, so that a receiver on the same machine (same monotonic clock)
// can measure the one-way latency. A real robot does not: no marker, no latency figure.
constexpr std::uint32_t kSimulatedStamp = 0x51AD57A7u;
inline std::array<std::uint32_t, 4> stampReserve(std::int64_t ns) {
  const auto u = static_cast<std::uint64_t>(ns);
  return {kSimulatedStamp, static_cast<std::uint32_t>(u), static_cast<std::uint32_t>(u >> 32), 0};
}
inline bool readStamp(const std::array<std::uint32_t, 4>& r, std::int64_t& ns) {
  if (r[0] != kSimulatedStamp) return false;
  ns = static_cast<std::int64_t>((static_cast<std::uint64_t>(r[2]) << 32) | r[1]);
  return true;
}

// Sleeps until an absolute monotonic time; returns how late it woke up [us].
inline double sleepUntil(std::int64_t ns) {
  const timespec t{static_cast<time_t>(ns / 1000000000), static_cast<long>(ns % 1000000000)};
  clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr);
  timespec now{};
  clock_gettime(CLOCK_MONOTONIC, &now);
  return 1e-3 * static_cast<double>(static_cast<std::int64_t>(now.tv_sec) * 1000000000 + now.tv_nsec - ns);
}

// Preallocated samples; add() does not allocate (samples beyond the capacity are counted, not stored).
class Samples {
 public:
  explicit Samples(std::size_t capacity) { v_.reserve(capacity); }
  void add(double x) {
    if (v_.size() < v_.capacity()) v_.push_back(x);
    else ++dropped_;
  }
  std::size_t size() const { return v_.size(); }
  void print(const char* name, const char* unit) {
    if (v_.empty()) {
      std::printf("%s: no samples\n", name);
      return;
    }
    std::sort(v_.begin(), v_.end());
    auto at = [&](double p) { return v_[static_cast<std::size_t>(p * static_cast<double>(v_.size() - 1))]; };
    std::printf("%s [%s]: P50 %.3f, P95 %.3f, P99 %.3f, P99.9 %.3f, max %.3f (%zu samples%s)\n", name, unit, at(0.5), at(0.95), at(0.99), at(0.999), v_.back(), v_.size(),
                dropped_ ? ", more not stored" : "");
  }

 private:
  std::vector<double> v_;
  long dropped_ = 0;
};

}  // namespace hc::apps
