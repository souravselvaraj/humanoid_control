// M0 GPU microbenchmarks (preliminary). These identify the costs that bound any GPU MPC backend:
// launch/synchronization round trips, CUDA Graph launch, small pinned transfers, FP32 vs FP64
// arithmetic throughput, and a small dense Cholesky (Riccati-block sized) single and batched.
// They are NOT a solver comparison (see PLAN.md section 7). Host-side wall-clock latencies include
// synchronization, i.e. what an MPC thread waiting on the GPU would observe.
#include <cuda_runtime.h>

#include "timing.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#define CUDA_CHECK(expr)                                                                     \
  do {                                                                                       \
    const cudaError_t err_ = (expr);                                                         \
    if (err_ != cudaSuccess) {                                                               \
      std::fprintf(stderr, "CUDA error %s at %s:%d\n", cudaGetErrorString(err_), __FILE__, __LINE__); \
      std::exit(1);                                                                          \
    }                                                                                        \
  } while (0)

using hc::bench::printRow;
using hc::bench::timeCalls;

namespace {

constexpr int kWarmup = 500;
constexpr int kReps = 10000;

__global__ void emptyKernel() {}

// 8 independent FMA chains per thread; bounded values (|a| < 1).
template <class T>
__global__ void fmaKernel(T* out, int iters, T a, T b) {
  const int tid = blockIdx.x * blockDim.x + threadIdx.x;
  T x0 = T(tid) * T(1e-6), x1 = x0 + T(1), x2 = x0 + T(2), x3 = x0 + T(3);
  T x4 = x0 + T(4), x5 = x0 + T(5), x6 = x0 + T(6), x7 = x0 + T(7);
  for (int i = 0; i < iters; ++i) {
    x0 = fma(x0, a, b); x1 = fma(x1, a, b); x2 = fma(x2, a, b); x3 = fma(x3, a, b);
    x4 = fma(x4, a, b); x5 = fma(x5, a, b); x6 = fma(x6, a, b); x7 = fma(x7, a, b);
  }
  out[tid] = x0 + x1 + x2 + x3 + x4 + x5 + x6 + x7;
}

// Right-looking Cholesky of one column-major n x n SPD matrix per block, in shared memory.
// A deliberately simple kernel: it measures what a straightforward per-stage factorization costs.
template <class T>
__global__ void cholKernel(const T* A, T* L, int n) {
  extern __shared__ unsigned char smem_raw[];
  T* s = reinterpret_cast<T*>(smem_raw);
  const T* a = A + static_cast<size_t>(blockIdx.x) * n * n;
  T* l = L + static_cast<size_t>(blockIdx.x) * n * n;
  for (int i = threadIdx.x; i < n * n; i += blockDim.x) s[i] = a[i];
  __syncthreads();
  for (int k = 0; k < n; ++k) {
    if (threadIdx.x == 0) s[k + k * n] = sqrt(s[k + k * n]);
    __syncthreads();
    const T d = s[k + k * n];
    for (int i = k + 1 + threadIdx.x; i < n; i += blockDim.x) s[i + k * n] /= d;
    __syncthreads();
    const int m = n - k - 1;
    for (int t = threadIdx.x; t < m * m; t += blockDim.x) {
      const int i = k + 1 + t % m, j = k + 1 + t / m;
      if (i >= j) s[i + j * n] -= s[i + k * n] * s[j + k * n];
    }
    __syncthreads();
  }
  for (int i = threadIdx.x; i < n * n; i += blockDim.x) l[i] = s[i];
}

void printDevice() {
  int dev = 0, driver = 0, runtime = 0;
  CUDA_CHECK(cudaGetDevice(&dev));
  cudaDeviceProp p{};
  CUDA_CHECK(cudaGetDeviceProperties(&p, dev));
  CUDA_CHECK(cudaDriverGetVersion(&driver));
  CUDA_CHECK(cudaRuntimeGetVersion(&runtime));
  int clock_khz = 0;
  CUDA_CHECK(cudaDeviceGetAttribute(&clock_khz, cudaDevAttrClockRate, dev));
  std::printf("# device: %s, sm_%d%d, %d SMs, max SM clock %.0f MHz, %.1f GiB, smem/block opt-in %zu B\n", p.name,
              p.major, p.minor, p.multiProcessorCount, clock_khz / 1e3, p.totalGlobalMem / 1073741824.0,
              p.sharedMemPerBlockOptin);
  std::printf("# CUDA driver %d, runtime %d, integrated=%d\n", driver, runtime, p.integrated);
}

void benchLaunch(cudaStream_t stream) {
  printRow("empty kernel launch + stream sync", timeCalls([&] {
    emptyKernel<<<1, 1, 0, stream>>>();
    CUDA_CHECK(cudaStreamSynchronize(stream));
  }, kWarmup, kReps));
  auto s = timeCalls([&] { emptyKernel<<<1, 1, 0, stream>>>(); }, kWarmup, kReps);
  CUDA_CHECK(cudaStreamSynchronize(stream));
  printRow("empty kernel enqueue only (no sync)", s);

  constexpr int kChain = 20;
  printRow("20 kernels launched individually + sync", timeCalls([&] {
    for (int i = 0; i < kChain; ++i) emptyKernel<<<1, 1, 0, stream>>>();
    CUDA_CHECK(cudaStreamSynchronize(stream));
  }, kWarmup, kReps / 4));

  cudaGraph_t graph;
  cudaGraphExec_t exec;
  CUDA_CHECK(cudaStreamBeginCapture(stream, cudaStreamCaptureModeGlobal));
  for (int i = 0; i < kChain; ++i) emptyKernel<<<1, 1, 0, stream>>>();
  CUDA_CHECK(cudaStreamEndCapture(stream, &graph));
  CUDA_CHECK(cudaGraphInstantiate(&exec, graph, 0));
  printRow("20-kernel CUDA graph launch + sync", timeCalls([&] {
    CUDA_CHECK(cudaGraphLaunch(exec, stream));
    CUDA_CHECK(cudaStreamSynchronize(stream));
  }, kWarmup, kReps / 4));
  CUDA_CHECK(cudaGraphExecDestroy(exec));
  CUDA_CHECK(cudaGraphDestroy(graph));
}

void benchTransfers(cudaStream_t stream) {
  const std::vector<size_t> sizes = {4u << 10, 64u << 10, 1u << 20, 8u << 20};
  void* host = nullptr;
  void* dev = nullptr;
  CUDA_CHECK(cudaMallocHost(&host, sizes.back()));
  CUDA_CHECK(cudaMalloc(&dev, sizes.back()));
  for (size_t bytes : sizes) {
    const std::string tag = std::to_string(bytes >> 10) + " KiB";
    auto s = timeCalls([&] {
      CUDA_CHECK(cudaMemcpyAsync(dev, host, bytes, cudaMemcpyHostToDevice, stream));
      CUDA_CHECK(cudaStreamSynchronize(stream));
    }, 100, 2000);
    printRow("H2D pinned " + tag + " + sync (extra=GB/s)", s, bytes / (s.median_us * 1e3));
    s = timeCalls([&] {
      CUDA_CHECK(cudaMemcpyAsync(host, dev, bytes, cudaMemcpyDeviceToHost, stream));
      CUDA_CHECK(cudaStreamSynchronize(stream));
    }, 100, 2000);
    printRow("D2H pinned " + tag + " + sync (extra=GB/s)", s, bytes / (s.median_us * 1e3));
  }
  CUDA_CHECK(cudaFreeHost(host));
  CUDA_CHECK(cudaFree(dev));
}

template <class T>
double fmaGflops(cudaStream_t stream, int sms) {
  const int block = 256, grid = sms * 16, iters = 8192;
  T* out = nullptr;
  CUDA_CHECK(cudaMalloc(&out, sizeof(T) * block * grid));
  cudaEvent_t e0, e1;
  CUDA_CHECK(cudaEventCreate(&e0));
  CUDA_CHECK(cudaEventCreate(&e1));
  fmaKernel<T><<<grid, block, 0, stream>>>(out, iters, T(0.999999), T(1e-7));  // warm-up
  std::vector<double> gflops;
  for (int r = 0; r < 20; ++r) {
    CUDA_CHECK(cudaEventRecord(e0, stream));
    fmaKernel<T><<<grid, block, 0, stream>>>(out, iters, T(0.999999), T(1e-7));
    CUDA_CHECK(cudaEventRecord(e1, stream));
    CUDA_CHECK(cudaEventSynchronize(e1));
    float ms = 0;
    CUDA_CHECK(cudaEventElapsedTime(&ms, e0, e1));
    gflops.push_back(2.0 * 8.0 * iters * double(block) * grid / (ms * 1e6));
  }
  std::sort(gflops.begin(), gflops.end());
  CUDA_CHECK(cudaEventDestroy(e0));
  CUDA_CHECK(cudaEventDestroy(e1));
  CUDA_CHECK(cudaFree(out));
  return gflops[gflops.size() / 2];
}

template <class T>
void benchCholesky(cudaStream_t stream, int n, int batch, const char* type) {
  std::mt19937 rng(3);
  std::normal_distribution<double> nd;
  std::vector<double> Ad(static_cast<size_t>(batch) * n * n);
  for (int b = 0; b < batch; ++b) {  // A = M M' + n I, column-major
    std::vector<double> M(static_cast<size_t>(n) * n);
    for (auto& x : M) x = nd(rng);
    for (int j = 0; j < n; ++j)
      for (int i = 0; i < n; ++i) {
        double acc = (i == j) ? n : 0.0;
        for (int k = 0; k < n; ++k) acc += M[i + k * n] * M[j + k * n];
        Ad[static_cast<size_t>(b) * n * n + i + j * n] = acc;
      }
  }
  std::vector<T> A(Ad.begin(), Ad.end()), L(A.size());
  T *dA = nullptr, *dL = nullptr;
  CUDA_CHECK(cudaMalloc(&dA, sizeof(T) * A.size()));
  CUDA_CHECK(cudaMalloc(&dL, sizeof(T) * A.size()));
  CUDA_CHECK(cudaMemcpy(dA, A.data(), sizeof(T) * A.size(), cudaMemcpyHostToDevice));
  const size_t smem = sizeof(T) * n * n;
  const int threads = 128;

  const std::string tag = std::string(type) + " n=" + std::to_string(n);
  printRow("chol 1 matrix launch+sync " + tag, timeCalls([&] {
    cholKernel<T><<<1, threads, smem, stream>>>(dA, dL, n);
    CUDA_CHECK(cudaStreamSynchronize(stream));
  }, kWarmup, kReps / 2));

  auto s = timeCalls([&] {
    cholKernel<T><<<batch, threads, smem, stream>>>(dA, dL, n);
    CUDA_CHECK(cudaStreamSynchronize(stream));
  }, 50, 2000);
  printRow("chol batch=" + std::to_string(batch) + " launch+sync " + tag + " (extra=us/mat)", s,
           s.median_us / batch);

  // Correctness: max over the batch of ||L L' - A||_F / ||A||_F, evaluated in double on the host.
  CUDA_CHECK(cudaMemcpy(L.data(), dL, sizeof(T) * L.size(), cudaMemcpyDeviceToHost));
  double worst = 0;
  for (int b = 0; b < batch; ++b) {
    const T* l = L.data() + static_cast<size_t>(b) * n * n;
    const double* a = Ad.data() + static_cast<size_t>(b) * n * n;
    double num = 0, den = 0;
    for (int j = 0; j < n; ++j)
      for (int i = j; i < n; ++i) {
        double acc = 0;
        for (int k = 0; k <= j; ++k) acc += double(l[i + k * n]) * double(l[j + k * n]);
        num += (acc - a[i + j * n]) * (acc - a[i + j * n]);
        den += a[i + j * n] * a[i + j * n];
      }
    worst = std::max(worst, std::sqrt(num / den));
  }
  std::printf("  chol %s residual max ||LL'-A||/||A|| = %.2e\n", tag.c_str(), worst);
  CUDA_CHECK(cudaFree(dA));
  CUDA_CHECK(cudaFree(dL));
}

}  // namespace

int main() {
  printDevice();
  int dev = 0, sms = 0;
  CUDA_CHECK(cudaGetDevice(&dev));
  CUDA_CHECK(cudaDeviceGetAttribute(&sms, cudaDevAttrMultiProcessorCount, dev));
  cudaStream_t stream;
  CUDA_CHECK(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));
  emptyKernel<<<1, 1, 0, stream>>>();  // context creation outside timed regions
  CUDA_CHECK(cudaStreamSynchronize(stream));

  hc::bench::printHeader();
  benchLaunch(stream);
  benchTransfers(stream);
  const double f32 = fmaGflops<float>(stream, sms), f64 = fmaGflops<double>(stream, sms);
  std::printf("# FMA throughput: FP32 %.0f GFLOP/s, FP64 %.0f GFLOP/s, ratio FP32/FP64 = %.1f\n", f32, f64, f32 / f64);
  for (int n : {24, 35, 70}) {
    benchCholesky<double>(stream, n, 256, "fp64");
    benchCholesky<float>(stream, n, 256, "fp32");
  }
  CUDA_CHECK(cudaStreamDestroy(stream));
  return 0;
}
