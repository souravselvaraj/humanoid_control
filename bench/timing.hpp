// Minimal timing helpers for microbenchmarks: repeated wall-clock measurement and order statistics.
// Results are latencies of individual calls (not averages of batches) so that tail behaviour
// (P95/P99/max) is visible.
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace hc::bench {

struct Stats {
  double median_us = 0, p95_us = 0, p99_us = 0, max_us = 0, mean_us = 0;
  std::size_t samples = 0;
};

inline Stats summarize(std::vector<double> ns) {
  Stats s;
  if (ns.empty()) return s;
  std::sort(ns.begin(), ns.end());
  auto pct = [&](double p) {
    const auto idx = static_cast<std::size_t>(std::ceil(p * static_cast<double>(ns.size()))) - 1;
    return ns[std::min(idx, ns.size() - 1)] * 1e-3;
  };
  double sum = 0;
  for (double v : ns) sum += v;
  s.median_us = pct(0.5);
  s.p95_us = pct(0.95);
  s.p99_us = pct(0.99);
  s.max_us = ns.back() * 1e-3;
  s.mean_us = sum / static_cast<double>(ns.size()) * 1e-3;
  s.samples = ns.size();
  return s;
}

// Prevents the compiler from optimizing away a computed value.
template <class T>
inline void doNotOptimize(const T& value) {
  asm volatile("" : : "r,m"(value) : "memory");
}

template <class F>
Stats timeCalls(F&& f, int warmup, int reps) {
  for (int i = 0; i < warmup; ++i) f();
  std::vector<double> ns;
  ns.reserve(static_cast<std::size_t>(reps));
  for (int i = 0; i < reps; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    f();
    const auto t1 = std::chrono::steady_clock::now();
    ns.push_back(std::chrono::duration<double, std::nano>(t1 - t0).count());
  }
  return summarize(std::move(ns));
}

inline void printHeader() {
  std::printf("%-44s %10s %10s %10s %10s %10s %8s\n", "benchmark", "median_us", "p95_us", "p99_us", "max_us",
              "extra", "n");
}

inline void printRow(const std::string& name, const Stats& s, double extra = NAN) {
  std::printf("%-44s %10.3f %10.3f %10.3f %10.3f %10.2f %8zu\n", name.c_str(), s.median_us, s.p95_us, s.p99_us,
              s.max_us, extra, s.samples);
}

}  // namespace hc::bench
