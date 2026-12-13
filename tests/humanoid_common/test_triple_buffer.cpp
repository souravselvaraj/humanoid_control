// TripleBuffer: semantics (latest publication wins, no torn reads) and a two-thread stress test with
// non-atomic Eigen payloads (run under ThreadSanitizer with the tsan preset).
#include "humanoid_common/triple_buffer.hpp"

#include <Eigen/Core>
#include <gtest/gtest.h>

#include <atomic>
#include <thread>

using hc::common::TripleBuffer;

TEST(TripleBuffer, ReaderSeesTheLatestPublication) {
  TripleBuffer<int> b;
  EXPECT_FALSE(b.update());
  b.back() = 1;
  b.publish();
  b.back() = 2;
  b.publish();  // overwrites the unread 1
  ASSERT_TRUE(b.update());
  EXPECT_EQ(b.front(), 2);
  EXPECT_FALSE(b.update());  // nothing new
  b.back() = 3;
  b.publish();
  ASSERT_TRUE(b.update());
  EXPECT_EQ(b.front(), 3);
}

namespace {
struct Payload {
  long seq = -1;
  Eigen::VectorXd data = Eigen::VectorXd::Zero(64);  // every entry = seq: a torn read would mix values
};
}  // namespace

TEST(TripleBuffer, TwoThreadStressHasNoTornReads) {
  TripleBuffer<Payload> b{Payload{}};
  constexpr long kN = 200000;
  std::atomic<bool> done{false};
  std::thread writer([&] {
    for (long i = 0; i < kN; ++i) {
      Payload& p = b.back();
      p.seq = i;
      p.data.setConstant(static_cast<double>(i));
      b.publish();
    }
    done.store(true, std::memory_order_release);
  });
  long last = -1, reads = 0, torn = 0, backwards = 0;
  while (!done.load(std::memory_order_acquire) || b.update()) {
    if (!b.update()) continue;
    const Payload& p = b.front();
    ++reads;
    if ((p.data.array() != static_cast<double>(p.seq)).any()) ++torn;
    if (p.seq <= last) ++backwards;
    last = p.seq;
  }
  writer.join();
  EXPECT_GT(reads, 0);
  EXPECT_EQ(torn, 0);
  EXPECT_EQ(backwards, 0);  // strictly newer publications only
}
