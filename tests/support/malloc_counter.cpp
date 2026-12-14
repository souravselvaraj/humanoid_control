#include "support/malloc_counter.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdlib>

#include <execinfo.h>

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
thread_local bool t_in_trace = false;
std::atomic<long> g_count{0};
unsigned long g_sizes[16];
// Diagnostics: with HC_MALLOC_TRACE_SIZE=n, a counted allocation of n bytes prints its call stack to stderr (glibc
// backtrace; symbol names need -rdynamic or addr2line on the printed addresses).
long traceSize() {
  static const long n = [] {
    const char* e = std::getenv("HC_MALLOC_TRACE_SIZE");
    return e ? std::atol(e) : -1L;
  }();
  return n;
}
inline void note(std::size_t n = 0) {
  if (t_counting && !t_in_trace) {
    const long i = g_count.fetch_add(1, std::memory_order_relaxed);
    if (i < 16) g_sizes[i] = n;
    if (traceSize() >= 0 && static_cast<long>(n) == traceSize()) {
      t_in_trace = true;
      void* frames[24];
      const int k = backtrace(frames, 24);
      backtrace_symbols_fd(frames, k, 2);
      t_in_trace = false;
    }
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
