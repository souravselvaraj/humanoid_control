# Benchmarks

Only measured results are recorded here. Each entry states hardware state, software versions, method and caveats. Laptop results are preliminary; **the Jetson is the decisive deployment benchmark** (PLAN.md §7). Raw outputs go to `bench_results/`, which is gitignored and local.

## M0 — microbenchmarks (2026-12-11, laptop)

### Setup

**Hardware**
- **CPU:** Intel Core Ultra 7 255H. Benchmarks are pinned to CPU 2, a P-core rated 5.1 GHz max, via unprivileged `sched_setaffinity`.
- **GPU:** RTX 5060 Laptop, sm_120, 26 SMs. It also drives the desktop display, and persistence mode is off. It was in P8 (≈330 MHz, 9.4 W) before the GPU run and in P0 (2730 MHz, 47 W) after it. Clock ramp-up may affect early samples.
- **Power and OS:** `intel_pstate`, governor `performance`, EPP `performance`, system76 profile "Performance", on AC power. Kernel 7.1.1, PREEMPT_DYNAMIC (not RT). No CPU isolation. The desktop session was running.

**Software**
- gcc 11.4, `-O3 -DNDEBUG` (Release), baseline ISA (D-007), `EIGEN_DONT_PARALLELIZE` (D-008).
- Eigen 3.4.1, Pinocchio 4.1.0, BLASFEO 0.1.4.3 (X64_INTEL_HASWELL).
- CUDA 12.9.86 (static cudart), driver 580.173.02.

**Method**
- Each row is the per-call wall-clock latency of an individual call (`std::chrono::steady_clock`), not a batch average.
- CPU: 2000 warm-up calls, then 20 000 samples.
- GPU latencies include `cudaStreamSynchronize`, i.e. what a waiting host thread observes. They were measured with the default device schedule flag (`cudaDeviceScheduleAuto`, which spin-waits for short waits) and an **unpinned** host thread. Blocking-sync scheduling or a pinned thread would change these numbers.
- Binaries: `bench/bench_m0_cpu.cpp`, `bench/bench_m0_gpu.cu`.

### CPU: dense kernels at MPC block sizes (µs; GFLOP/s at the median)
| kernel | n=24 | n=35 | n=48 | n=70 | GFLOP/s |
|---|---|---|---|---|---|
| BLASFEO `dgemm_nt` C += ABᵀ, median | 0.410 | 1.369 | 3.284 | 10.781 | 63–67 |
| BLASFEO `dgemm_nt`, P99 | 0.478 | 1.850 | 4.223 | 14.194 | |
| BLASFEO `dpotrf_l`, median | 0.256 | 0.537 | 0.915 | 2.448 | 18–47 |
| Eigen GEMM (baseline ISA), median | 1.205 | 4.023 | 9.442 | 28.905 | 21–24 |
| Eigen LLT, median | 0.616 | 2.310 | 3.929 | 10.510 | 6–11 |

Maximum latencies reached 3.5–141 µs: tail outliers on a non-isolated, non-RT desktop system.

BLASFEO's Cholesky factor was checked against its input: ‖LLᵀ − S‖/‖S‖ ≤ 1e-12.

### CPU: Pinocchio kernels on G1 23-DoF rev_1_0 (µs; random configurations)
| kernel | median | P95 | P99 | max |
|---|---|---|---|---|
| FK + frame placements | 0.876 | 1.117 | 1.214 | 14.3 |
| `computeCentroidalMap` (A_G) | 1.181 | 1.345 | 1.464 | 9.97 |
| joint Jacobians + 2 foot frame Jacobians | 1.333 | 1.639 | 1.886 | 9.30 |
| `computeCentroidalDynamicsDerivatives` | 7.448 | 8.552 | 9.687 | 76.1 |
| MPC stage bundle (A_G + Jacobians + centroidal derivatives) | 9.964 | 11.894 | 13.574 | 32.2 |
| `crba` (M) | 1.670 | 2.049 | 2.226 | 6.79 |
| `nonLinearEffects` (b) | 2.279 | 2.705 | 2.895 | 16.6 |

### GPU: overheads and small dense kernels
| measurement | median µs | P99 µs | max µs | note |
|---|---|---|---|---|
| empty kernel launch + sync | 6.26 | 7.87 | 21.8 | round trip |
| enqueue only | 1.86 | 2.70 | 12.2 | |
| 20 kernels, individual launches + sync | 41.97 | 45.22 | 186 | |
| 20-kernel CUDA Graph + sync | 12.84 | 14.09 | 125 | 3.3× less than individual |
| H2D pinned 4 KiB + sync | 6.01 | 7.69 | 160 | |
| H2D pinned 1 MiB + sync | 132.9 | 160.8 | 686 | ≈7.9 GB/s |
| H2D pinned 8 MiB + sync | 1024.7 | 1571.8 | 1799 | ≈8.2 GB/s |
| D2H pinned 8 MiB + sync | 1062.3 | 1288.6 | 1356 | ≈7.9 GB/s |

FMA throughput, median of 20 runs: **FP32 16 892 GFLOP/s, FP64 291 GFLOP/s, a ratio of 58**.

Shared-memory right-looking Cholesky, one block per matrix, 128 threads:

| n | precision | single matrix launch + sync, median µs | batch 256, µs per matrix | max relative residual |
|---|---|---|---|---|
| 24 | FP64 | 25.1 | 0.16 | 2.5e-16 |
| 24 | FP32 | 15.8 | 0.09 | 1.2e-7 |
| 35 | FP64 | 39.2 | 0.41 | 3.5e-16 |
| 35 | FP32 | 23.2 | 0.17 | 1.5e-7 |
| 70 | FP64 | 130.8 | 2.51 | 3.6e-16 |
| 70 | FP32 | 85.9 | 1.10 | 1.9e-7 |

### Interpretation
These are preliminary microbenchmarks, not solver comparisons.

- **The Pinocchio part of per-stage linearization is about 10 µs on one P-core.** That is about 0.25 ms for N = 25 and 0.5 ms for N = 50, before parallelization across stages.
  - This is a **lower bound** on stage linearization. It excludes `dIntegrate`, the A_b solve, chain-rule assembly of A_k/B_k and the constraint Jacobians, which will run in baseline-ISA Eigen (D-007). The full figure is measured in M6.
  - A GPU alternative (M10) has to beat the full figure end-to-end.
- **Single-problem GPU latency is dominated by synchronization and sequential dependencies:**
  - A host-observed round trip costs ≥ 6 µs.
  - A *naive* per-matrix GPU Cholesky (n = 35, FP64) takes 39 µs, against 0.54 µs for BLASFEO on one core.
  - The kernel is deliberately simple: one thread computes each pivot, with three block barriers per column. An optimized warp-level kernel would be several times faster, so this is an upper bound on GPU latency, not a verdict.
- **Batched throughput is where the GPU competes:**
  - 256 independent n = 35 factorizations take 0.41 µs per matrix in FP64, comparable to one CPU core.
  - In FP32 they take 0.17 µs per matrix, about 3× better than one core.
  - This supports the batched-workload direction in PLAN.md §7.
- **FP64 is 1/58 of FP32 on this GPU.** Its absolute FP64 throughput (291 GFLOP/s) is below the aggregate of the six P-cores running BLASFEO (≈6 × 65 GFLOP/s, if the cores scale linearly; not measured).
- **Transfers are slow at this link speed.** A per-SQP-iteration upload of several MB would cost about 1 ms.
- **The Jetson (unified memory, weaker CPU) may change every conclusion above.** Not measured yet: no access (PROGRESS.md).
