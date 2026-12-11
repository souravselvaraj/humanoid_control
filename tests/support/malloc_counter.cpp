#include "support/malloc_counter.hpp"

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
std::atomic<bool> g_counting{false};
std::atomic<long> g_count{0};
inline void note() {
  if (g_counting.load(std::memory_order_relaxed)) g_count.fetch_add(1, std::memory_order_relaxed);
}
}  // namespace

extern "C" {
void* malloc(std::size_t n) { note(); return __libc_malloc(n); }
void* calloc(std::size_t a, std::size_t b) { note(); return __libc_calloc(a, b); }
void* realloc(void* p, std::size_t n) { note(); return __libc_realloc(p, n); }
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
  g_counting.store(true);
}
long stopCountingAllocations() {
  g_counting.store(false);
  return g_count.load();
}
}  // namespace hc::test
