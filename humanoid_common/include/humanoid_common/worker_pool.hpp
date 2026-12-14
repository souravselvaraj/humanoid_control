// Persistent fork-join worker pool for independent per-stage computations of the MPC (D-053).
//
// - Threads are created once (constructor) and joined in the destructor: no thread creation per MPC tick.
// - run(n, f) calls f(i) for every i in [0, n) and returns when all calls have finished. The calling thread takes part.
// - Deterministic assignment: with T = threads(), item i runs on participant i mod T (participant 0 is the caller).
//   Results must be written to per-item storage; the caller assembles them after run() in a fixed order, so the
//   outcome is independent of timing and equal to a serial loop (no shared mutable state, no reductions inside f).
// - No allocation in run(): f is passed by reference through a type-erased pointer pair (no std::function).
// - Synchronization: a release/acquire generation counter. Helpers spin for at most spin_us after their last item (the
//   MPC issues several back-to-back regions per solve), then block on a condition variable (between MPC ticks).
//   Completion is an atomic countdown the caller spins on.
// - hold() / release(): while held, idle helpers spin instead of sleeping, and hold() wakes sleeping ones. The MPC holds
//   the pool for one request, so regions after a long serial phase (the HPIPM solve) do not pay a wake-up from a deep
//   idle state, and the wake-up at the start of a request overlaps the serial configuration. Costs: the helper cores
//   spin (with pause) for the request's duration.
// - f must not throw (it runs inside the MPC's real-time path); f must not call run() (no nesting) and must not use
//   Eigen or OpenMP parallelism (EIGEN_DONT_PARALLELIZE is defined project-wide).
// - threads() == 1: no helper threads; run() is the serial loop (the reference).
// Helper threads may be pinned to CPUs (pthread affinity of our own threads; unprivileged).
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#if defined(__x86_64__) || defined(__i386__)
#include <immintrin.h>
#endif
#include <pthread.h>
#include <sched.h>

namespace hc::common {

class WorkerPool {
 public:
  // threads: participants including the caller (>= 1). cpus: optional CPU per helper (size threads - 1, or empty).
  explicit WorkerPool(int threads, double spin_us = 200.0, const std::vector<int>& cpus = {})
      : threads_(threads < 1 ? 1 : threads), spin_ns_(static_cast<std::int64_t>(spin_us * 1e3)) {
    if (!cpus.empty() && static_cast<int>(cpus.size()) != threads_ - 1)
      throw std::invalid_argument("WorkerPool: one CPU per helper thread expected");
    helpers_.reserve(static_cast<std::size_t>(threads_ - 1));
    for (int id = 1; id < threads_; ++id) {
      helpers_.emplace_back([this, id] { helperLoop(id); });
      if (!cpus.empty()) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cpus[static_cast<std::size_t>(id - 1)], &set);
        if (pthread_setaffinity_np(helpers_.back().native_handle(), sizeof(set), &set) != 0) {
          shutdown();
          throw std::runtime_error("WorkerPool: cannot pin a helper to CPU " + std::to_string(cpus[static_cast<std::size_t>(id - 1)]));
        }
      }
    }
  }
  ~WorkerPool() { shutdown(); }
  WorkerPool(const WorkerPool&) = delete;
  WorkerPool& operator=(const WorkerPool&) = delete;

  int threads() const { return threads_; }

  // Keep idle helpers spinning (and wake sleeping ones) until release(). Called by the region-issuing thread.
  void hold() {
    if (threads_ == 1) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      hold_.store(true, std::memory_order_release);
    }
    cv_.notify_all();
  }
  void release() { hold_.store(false, std::memory_order_release); }

  // f(i) for i in [0, n); returns when every call has returned. Call from one thread at a time (the MPC thread).
  template <class F>
  void run(int n, F& f) {
    if (threads_ == 1 || n <= 1) {
      for (int i = 0; i < n; ++i) f(i);
      return;
    }
    ctx_ = static_cast<void*>(&f);
    call_ = [](void* c, int i) { (*static_cast<F*>(c))(i); };
    n_ = n;
    remaining_.store(threads_ - 1, std::memory_order_relaxed);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      generation_.fetch_add(1, std::memory_order_release);
    }
    cv_.notify_all();  // no system call when no helper sleeps
    for (int i = 0; i < n; i += threads_) f(i);
    while (remaining_.load(std::memory_order_acquire) != 0) pause();
  }
  // Convenience for rvalue lambdas.
  template <class F>
  void run(int n, F&& f) {
    F local(std::forward<F>(f));
    run(n, local);
  }

 private:
  static void pause() {
#if defined(__x86_64__) || defined(__i386__)
    _mm_pause();
#else
    std::this_thread::yield();
#endif
  }

  void helperLoop(int id) {
    std::uint64_t seen = 0;
    for (;;) {
      // Bounded spin for the next region, then sleep until one is issued (or shutdown).
      const auto spin_end = std::chrono::steady_clock::now() + std::chrono::nanoseconds(spin_ns_);
      std::uint64_t g = generation_.load(std::memory_order_acquire);
      while (g == seen && !stop_.load(std::memory_order_acquire) &&
             (hold_.load(std::memory_order_acquire) || std::chrono::steady_clock::now() < spin_end)) {
        pause();
        g = generation_.load(std::memory_order_acquire);
      }
      if (g == seen && !stop_.load(std::memory_order_acquire)) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [&] {
          return generation_.load(std::memory_order_acquire) != seen || stop_.load(std::memory_order_acquire) ||
                 hold_.load(std::memory_order_acquire);
        });
        g = generation_.load(std::memory_order_acquire);
      }
      if (stop_.load(std::memory_order_acquire)) return;
      if (g == seen) continue;  // woken by hold(): spin for the next region
      seen = g;
      const int n = n_;
      void* const ctx = ctx_;
      void (*const call)(void*, int) = call_;
      for (int i = id; i < n; i += threads_) call(ctx, i);
      remaining_.fetch_sub(1, std::memory_order_release);
    }
  }

  void shutdown() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_.store(true, std::memory_order_release);
    }
    cv_.notify_all();
    for (auto& t : helpers_)
      if (t.joinable()) t.join();
    helpers_.clear();
  }

  const int threads_;
  const std::int64_t spin_ns_;
  std::vector<std::thread> helpers_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::atomic<std::uint64_t> generation_{0};
  std::atomic<int> remaining_{0};
  std::atomic<bool> stop_{false};
  std::atomic<bool> hold_{false};
  // Region data: written by the caller before the release increment of generation_, read by helpers after acquiring it.
  void* ctx_ = nullptr;
  void (*call_)(void*, int) = nullptr;
  int n_ = 0;
};

}  // namespace hc::common
