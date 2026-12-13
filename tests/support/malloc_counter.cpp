#include "support/malloc_counter.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstddef>

extern "C" {
void* __libc_malloc(std::size_t);
void* __libc_calloc(std::size_t, std::size_t);
void* __libc_realloc(void*, std::size_t);
void __libc_free(void*);
void* __libc_memalign(std::size_t, std::size_t);
}

namespace {
// Counting is per thread: only allocations made by the thread that called startCountingAllocations() are
// counted (a concurrent worker thread, e.g. the MPC in the realtime scheduler, is not).
thread_local bool t_counting = false;
std::atomic<long> g_count{0};
unsigned long g_sizes[16];
inline void note(std::size_t n = 0) {
  if (t_counting) {
    const long i = g_count.fetch_add(1, std::memory_order_relaxed);
    if (i < 16) g_sizes[i] = n;
  }
}
}  // namespace

extern "C" {
void* malloc(std::size_t n) { note(n); return __libc_malloc(n); }
void* calloc(std::size_t a, std::size_t b) { note(a * b); return __libc_calloc(a, b); }
void* realloc(void* p, std::size_t n) { note(n); return __libc_realloc(p, n); }
void free(void* p) { __libc_free(p); }
void* memalign(std::size_t a, std::size_t n) { note(); return __libc_memalign(a, n); }
void* aligned_alloc(std::size_t a, std::size_t n) { note(); return __libc_memalign(a, n); }
int posix_memalign(void** p, std::size_t a, std::size_t n) {
  note();
  void* r = __libc_memalign(a, n);
  if (r == nullptr) return ENOMEM;
  *p = r;
  return 0;
}
}

namespace hc::test {
void startCountingAllocations() {
  g_count.store(0);
  t_counting = true;
}
long stopCountingAllocations() {
  t_counting = false;
  return g_count.load();
}
int recordedAllocationSizes(unsigned long* sizes, int capacity) {
  const int n = static_cast<int>(std::min<long>(g_count.load(), std::min(capacity, 16)));
  for (int i = 0; i < n; ++i) sizes[i] = g_sizes[i];
  return n;
}
}  // namespace hc::test
