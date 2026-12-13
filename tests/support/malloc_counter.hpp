// Test support: counts heap allocations by interposing malloc/calloc/realloc/memalign in the test
// executable (operator new and Eigen allocate through malloc; HPIPM/BLASFEO are C). Link only into
// tests that need it (not compatible with sanitizer builds that also interpose malloc).
#pragma once

namespace hc::test {
void startCountingAllocations();  // counts the CALLING thread's allocations only
long stopCountingAllocations();   // number of allocations since start
// Sizes of the first (up to 16) allocations recorded since the last start (diagnostics).
int recordedAllocationSizes(unsigned long* sizes, int capacity);
}  // namespace hc::test
