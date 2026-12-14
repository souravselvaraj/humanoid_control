// humanoid_common: the persistent fork-join worker pool of the MPC's stage-parallel evaluation (D-053).
// Also run under ThreadSanitizer (tsan preset).
#include "humanoid_common/worker_pool.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <map>
#include <thread>
#include <vector>

using hc::common::WorkerPool;

// Every item runs exactly once, on participant i mod T (participant 0 = the caller), and run() returns only after all
// of them: the deterministic assignment the MPC relies on.
TEST(WorkerPool, EveryItemRunsOnceOnItsAssignedParticipant) {
  for (int threads : {1, 2, 3, 4}) {
    WorkerPool pool(threads);
    for (int n : {0, 1, 2, 3, 5, 26, 64}) {
      std::vector<int> count(static_cast<std::size_t>(n), 0);
      std::vector<std::thread::id> who(static_cast<std::size_t>(n));
      auto f = [&](int i) {
        ++count[static_cast<std::size_t>(i)];  // per-item storage: no shared mutable state
        who[static_cast<std::size_t>(i)] = std::this_thread::get_id();
      };
      pool.run(n, f);
      for (int i = 0; i < n; ++i) EXPECT_EQ(count[static_cast<std::size_t>(i)], 1) << "threads " << threads << " n " << n << " i " << i;
      if (n > 1) {
        EXPECT_EQ(who[0], std::this_thread::get_id());
        for (int i = 0; i < n; ++i) EXPECT_EQ(who[static_cast<std::size_t>(i)], who[static_cast<std::size_t>(i % threads)]);
        std::map<std::thread::id, int> distinct;
        for (int i = 0; i < std::min(n, threads); ++i) distinct[who[static_cast<std::size_t>(i)]] = 1;
        EXPECT_EQ(static_cast<int>(distinct.size()), std::min(n, threads));
      }
    }
  }
}

// Many back-to-back regions (helpers spinning) and regions after the helpers went to sleep (longer than the spin
// window): every region completes with all its writes visible to the caller.
TEST(WorkerPool, BackToBackRegionsAndRegionsAfterSleeping) {
  WorkerPool pool(4, 50.0);
  std::vector<double> out(26, 0.0);
  const std::vector<double> in = [] {
    std::vector<double> v(26);
    for (std::size_t i = 0; i < v.size(); ++i) v[i] = 0.5 * static_cast<double>(i);
    return v;
  }();
  for (int rep = 0; rep < 20000; ++rep) {
    auto f = [&](int i) { out[static_cast<std::size_t>(i)] = in[static_cast<std::size_t>(i)] * rep; };
    pool.run(26, f);
    for (int i = 0; i < 26; ++i) ASSERT_EQ(out[static_cast<std::size_t>(i)], in[static_cast<std::size_t>(i)] * rep);
    if (rep % 5000 == 4999) std::this_thread::sleep_for(std::chrono::milliseconds(2));  // helpers block on the condition
  }
}

// Construction and destruction (clean shutdown, also with helpers asleep or spinning), repeatedly.
TEST(WorkerPool, CleanShutdown) {
  for (int rep = 0; rep < 200; ++rep) {
    WorkerPool pool(1 + rep % 4, rep % 2 ? 0.0 : 500.0);
    std::atomic<int> sum{0};
    auto f = [&](int i) { sum.fetch_add(i, std::memory_order_relaxed); };
    if (rep % 3) {
      pool.run(10, f);
      EXPECT_EQ(sum.load(), 45);
    }
  }
}

// Helper pinning: an invalid CPU list size is refused (one CPU per helper).
TEST(WorkerPool, RefusesAMismatchedCpuList) {
  EXPECT_THROW(WorkerPool(3, 10.0, {0}), std::invalid_argument);
}

// hold() / release() (D-053): held helpers keep spinning across gaps longer than the spin window (the HPIPM solve
// between two regions of one MPC request), sleeping ones are woken by hold(); regions stay correct either way.
TEST(WorkerPool, HoldKeepsHelpersAvailableAcrossLongGaps) {
  WorkerPool pool(3, 20.0);
  std::vector<int> out(12, 0);
  for (int rep = 0; rep < 50; ++rep) {
    pool.hold();
    for (int region = 0; region < 3; ++region) {
      std::this_thread::sleep_for(std::chrono::microseconds(500));  // longer than the spin window
      auto f = [&](int i) { out[static_cast<std::size_t>(i)] = rep * 10 + region; };
      pool.run(12, f);
      for (int v : out) ASSERT_EQ(v, rep * 10 + region);
    }
    pool.release();
    std::this_thread::sleep_for(std::chrono::microseconds(200));  // helpers go back to sleep
  }
}
