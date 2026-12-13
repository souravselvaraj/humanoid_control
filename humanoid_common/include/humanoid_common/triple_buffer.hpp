// Lock-free single-producer / single-consumer triple buffer (PLAN §8). Three preallocated slots: the
// writer fills its back slot and publishes it by an atomic exchange with the middle slot; the reader
// swaps the middle slot into its front slot when it holds new data. Each slot has exactly one owner at a
// time (writer: back; reader: front; nobody: middle), so plain (non-atomic) data - Eigen vectors included -
// is safely handed over: the exchange is release (writer) / acquire (reader). Neither side ever blocks or
// allocates; the reader always sees the most recent complete publication (older ones are overwritten).
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

namespace hc::common {

template <class T>
class TripleBuffer {
 public:
  TripleBuffer() = default;
  explicit TripleBuffer(const T& init) { slots_.fill(init); }  // preallocate every slot like init

  // ---- writer (one thread) ----
  T& back() { return slots_[back_]; }
  void publish() {
    // middle_ holds an index and a "fresh" bit; hand the back slot over and take the old middle slot.
    const std::uint8_t old = middle_.exchange(static_cast<std::uint8_t>(back_ | kFresh), std::memory_order_acq_rel);
    back_ = old & kIndex;
  }

  // ---- reader (one thread) ----
  // Returns true if a new publication was swapped in; front() is then the most recent one.
  bool update() {
    if (!(middle_.load(std::memory_order_relaxed) & kFresh)) return false;
    const std::uint8_t old = middle_.exchange(front_, std::memory_order_acq_rel);
    front_ = old & kIndex;
    return true;
  }
  const T& front() const { return slots_[front_]; }
  T& frontMutable() { return slots_[front_]; }  // the reader owns it until its next update()

 private:
  static constexpr std::uint8_t kIndex = 0x3, kFresh = 0x4;
  std::array<T, 3> slots_;  // default-initialized (explicit default constructors allowed)
  std::uint8_t back_ = 0, front_ = 1;
  std::atomic<std::uint8_t> middle_{2};
};

}  // namespace hc::common
