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

## M1 — performance investigation (2026-12-11, laptop; requested review)

Raw logs are in `docs/benchmark_logs/`; each log header states its binary and settings.
- Part A/B profile: commit `e77e81e` (`bench_m1_profile 2 100 AB`).
- Part C: commit `1e93f65` (`bench_m1_profile 2 60 C`).
- Pendulum: commit `1e93f65` (`bench_m1_pendulum_cases`, `bench_m1_mpc_pendulum`).
- Every result is Release (`-O3 -DNDEBUG`, gcc 11.4) on one pinned P-core (CPU 2) with the `performance` governor, BLASFEO X64_INTEL_HASWELL, HPIPM 0.1.4 BALANCE.
- Tolerances are 1e-8 unless stated. "Accepted" means HPIPM Success **and** the independent KKT check.

### What "28 ms" was
**It was not a pendulum solve.** It is the latency of one HPIPM QP solve on the synthetic humanoid-shaped QP (nx = nu = 24, N = 10) when it hits the 100-iteration cap: 100 × ≈0.28 ms per IPM iteration. That happened in 0.03% of feasible samples, and in 100% of the deliberately degenerate "near-dependent equalities, raw" case.

Pendulum (nx = 2, nu = 1, RK4, input and ω boxes, nonlinear wall row), Release:

| case | N = 30 (1.5 s) | N = 60 (3 s) |
|---|---|---|
| (1) cold full nonlinear convergence | 0.40 ms (3 SQP / 15 IPM its) | 1.78 ms (5 / 36) |
| (2) one SQP iteration | 0.13 ms | 0.36 ms |
| (3) one HPIPM QP solve | 0.13 ms | 0.27 ms |
| (4) warm-started RTI update (1 SQP it, ~3 IPM its) | 0.09 ms | 0.18 ms |
| (5) entire closed loop, 200 ticks incl. plant | 18.5 ms | 37.7 ms |

### A. Single QP solves on humanoid-shaped data (median ms; x0 perturbed per sample, n = 100)
The shape is nx = nu ∈ {24, 35}, N ∈ {25, 50}. Every stage has:
- boxes on all inputs and on 12 states;
- 32 one-sided cone rows on 12 "wrench" inputs;
- 12 stance equality rows (lb = ub);
- a 5-stage contact schedule implemented with masks.

| variant | 24/25 | 24/50 | 35/25 | 35/50 | IPM its | accepted |
|---|---|---|---|---|---|---|
| our wrapper, BALANCE | 5.83 | 12.98 | 11.16 | 31.16 | 16–18 | 100% |
| raw HPIPM C API, same data | 5.63 | 12.96 | 10.75 | 30.81 | 16–18 | 100% |
| — wrapper pack vs raw pack (µs) | 78 vs 33 | 181 vs 89 | 150 vs 78 | 484 vs 232 | | |
| masked rows physically removed | 4.65 | 9.78 | 9.63 | 24.38 | same | 100% |
| equalities projected out (QP solve only) | 2.42 | 5.38 | 6.20 | 14.57 | 16–18 | 100% |
| — naive projection cost (test helper) | 0.58 | 1.16 | 1.53 | 3.26 | | |
| partial condensing, N2 = N/2 | 8.74 | 18.94 | 16.73 | 42.78 | same | 99–100% |
| **OCS2-equivalent: no inequalities, no equalities** (unconstrained LQ) | **0.09** | **0.20** | **0.23** | **0.52** | 0 | 100% |
| equalities only (no inequalities) | 0.83 | 1.96 | 1.87 | 4.11 | 6–7 | 100% |

Other modes on the constrained QP:
- SPEED and SPEED_ABS: **0% accepted at 1e-8**, 0–23% at 1e-6.
- ROBUST: 2× BALANCE.
- BALANCE at 1e-6: 0.75× the time, 100% accepted (judged at 1e-5).

### B. SQP on the same structure with nonlinear dynamics (x⁺ = Ax + Bu + b + 0.3 tanh(Mx))
The constraints are built around the nonlinear nominal trajectory, so the problem is feasible.

| | 24/25 | 24/50 | 35/25 | 35/50 |
|---|---|---|---|---|
| **warm RTI tick** (1 SQP it), median / P99 ms | **4.80 / 7.05** | **11.70 / 15.28** | **11.64 / 17.13** | **26.62 / 35.09** |
| — of which HPIPM solve (ms) | 4.26 (89%) | 10.26 (88%) | 10.48 (90%) | 23.26 (87%) |
| — evaluation (values + Jacobians), µs | 218 | 522 | 464 | 1304 |
| — linearization (QP construction), µs | 76 | 230 | 208 | 546 |
| — pack / KKT check / line search / residuals, µs | 85 / 57 / 49 / 58 | 183 / 142 / 143 / 129 | 153 / 114 / 109 / 104 | 350 / 492 / 435 / 230 |
| IPM iterations per RTI tick | 13.2 | 14.2 | 13.8 | 14.0 |
| full SQP (perturbed guess): median ms, SQP its, IPM its total | 34.2, 6.5, 88 | 83.5, 7.2, 104 | 78.7, 6.9, 97 | 202.6, 7.7, 110 |
| solver construction (all workspaces, once) | 0.23 ms | 0.49 ms | 0.42 ms | 1.58 ms |

- **Heap allocations inside 200 RTI solves: 0** at every size.
- No numerical differentiation (all Jacobians are analytic).
- No workspace re-creation.
- The 2.5–4× faster linearization in these rows comes from skipping J·Fx when J = I (Euclidean states); `e77e81e` includes it.
- The line-search figure includes the trial evaluation (`eval(values)`).

### C. Why one BALANCE IPM iteration costs about 4 Riccati solves (commit `1e93f65`, n = 60)
Cost per IPM iteration is given in units of one unconstrained Riccati solve on the same data (0.10 / 0.16 / 0.19 / 0.41 ms). The "LQ-fallback" and refinement columns come from HPIPM's per-iteration statistics: column 13 marks an iteration that fell back from Cholesky to LQ, columns 14–15 count refinement steps.

| variant (constrained QP unless noted) | per-it 24/25 | 24/50 | 35/25 | 35/50 | LQ-fallback its | refine steps/it | accepted |
|---|---|---|---|---|---|---|---|
| BALANCE default (lq_fact = 1, itref_corr = 2) | 3.60 | 4.38 | 3.61 | 4.12 | 17–21% | 0.32–0.36 | 100% |
| BALANCE, lq_fact = 0 | 2.70 | 3.56 | 2.77 | 2.91 | 0 | 0.66–0.85 | **0%** |
| BALANCE, itref_corr = 0 | 6.09 | 7.57 | 6.95 | 6.98 | 80–84% | 0 | **0%** (100 its) |
| BALANCE, both off (≈ SPEED) | 2.11 | 2.75 | 2.25 | 2.34 | 0 | 0 | **0%** |
| inequalities only (no equality rows), BALANCE | 1.84 | 2.22 | 1.99 | 2.27 | 0–8% | 0.05–0.16 | 98–100% |
| equalities projected out, BALANCE 1e-8 | 1.55 | 1.85 | 2.01 | 1.97 | 0 | ≤0.08 | 100% |
| — total solve ms (1e-8 / 1e-6) | 2.42 / 2.23 | 5.39 / 4.72 | 6.18 / 5.66 | 14.64 / 12.85 | | | 100% / 100% |

In-place re-creation of all HPIPM structures in preallocated max-size buffers takes 0.06 / 0.15 / 0.13 / 0.26 ms with no heap allocation. Dimension changes per contact mode are therefore feasible without reallocation; this removes D-011's objection.

**Reading.**
- With lb = ub equality pairs, BALANCE's LQ fallback (about 1 iteration in 5) and iterative refinement are **required** for accuracy: disabling either gives 0% acceptance. Together they roughly double the cost per iteration.
- Without equality pairs, whether projected or absent, an iteration costs about 1.5–2.3 Riccati-equivalents (predictor-corrector plus inequality rows), with fallbacks rare.
- The iteration count (15–18) does not change in any variant.

### OCS2 comparison, function by function
Source: OCS2 `ocs2_sqp` @2638675.

| step | OCS2 | ours |
|---|---|---|
| linearization | `setupQuadraticSubproblem`, 4-thread pool, CppAD codegen derivatives, RK2 sensitivities, per-stage equality projection (`projectTranscription`, LU/QR) | single-threaded `evaluate` + `linearize`, analytic derivatives from the problem, J = I fast path, no projection |
| QP given to HPIPM | dynamics + cost (+ equality rows if not projected); **all box/inequality pointers `nullptr`** (`HpipmInterface.cpp:252–284`); inequalities are relaxed-barrier cost terms | dynamics + cost + boxes + 32 cone rows + 12 equality rows (lb = ub), masks |
| HPIPM memory | created in the constructor; re-created when dims change | created once, never reallocated (fixed dims + masks) |
| HPIPM settings | SPEED, iter_max 30, tol_stat 1e-6, others 1e-8 | BALANCE, iter_max 50, all 1e-8 |
| data hand-off | `d_ocp_qp_set_all` with pointers, plus per-solve `std::vector` allocations | per-stage setters + input validation, no allocation |
| IPM iterations per QP | 0–1 (unconstrained LQ) | 13–18 |
| step acceptance | filter line search | ℓ1 merit + Armijo |
| convergence test | step RMS < 1e-6 or cost change < 1e-4 | NLP KKT residuals (QP KKT at Δ = 0) |
| independent checks | none | KKT check of every QP (1–2% of the tick) |

**Conclusion.** Neither our SQP nor our HPIPM wrapper has unexplained overhead. Wrapper and raw HPIPM agree; the SQP's own work is 10–13% of a tick. The 50–60× gap to an OCS2-style subproblem has two factors:
1. The interior point needs about 16–18 iterations for hard inequalities. This is inherent to an IPM solving the QP to 1e-8.
2. Each iteration costs about 4 Riccati-equivalents instead of about 2, because lb = ub equality pairs trigger LQ-fallback factorizations and iterative refinement (part C). Projecting the equalities out removes this factor.

### Levers (each measured separately; combinations not measured)
| lever | measured effect | cost / caveat |
|---|---|---|
| project equalities out (null space) | QP solve 0.47× | per-mode dimensions (in-place HPIPM re-creation: 0.06–0.26 ms, no heap, part C); projection cost must be engineered (test helper 0.6–3.3 ms); needs full row rank |
| BALANCE at tolerance 1e-6 instead of 1e-8 | 0.75× | looser QP solve; acceptance judged at 1e-5 (a tolerance trade, not free) |
| remove masked rows (per-mode dims) | 0.75–0.85× | contained in "project" when combined |
| SPEED / SPEED_ABS | — | not usable: 0–23% accepted |
| partial condensing (acados default) | 1.5–3.5× **slower** | nx = nu |
| skip J·Fx for Euclidean states | linearization 2.5–4× faster | done (`e77e81e`) |
| parallel stage linearization | ≤ evaluation + linearization share: ~8–10% of an RTI tick here | not yet useful; M6/M7 with Pinocchio |

### Closed-loop: is one SQP iteration per tick enough? (pendulum, N = 30, 200 ticks, unmodelled 0.2 N m)
| scenario | converged SQP | RTI-1 | RTI-2 |
|---|---|---|---|
| A steady disturbance: final error / rejected ticks | 0.0172 rad / 0 | 0.0172 / 0 | 0.0172 / 0 |
| B + impulse kick at 1 s: final error / rejected | 0.22 rad / 15 | **2.60 rad (falls) / 51** | 0.22 / 15 |
| C unholdable start (soft constraints) | 2.45 / 0, P95 latency 51 ms | 2.72 / 0 | 2.55 / 0 |

**One iteration per tick is not sufficient in general here.** After a large disturbance, RTI-1 diverges while RTI-2 matches converged SQP. "Rejected" ticks are QP failures after the kick: with hard state constraints the post-kick QPs are infeasible, and the previous input was held. That supports soft state constraints (D-014) plus a proper fallback (M8).

### Open items
- **Poorly conditioned variant:** cost weights 10^±3, state scaling 10^±1.5, accepted 7.9% (`bench_m1_ocp_qp`, mostly MinStep). Problem scaling and preconditioning are not yet investigated.
- **SPEED on the projected QP:** fails (9–59% accepted) even without lb = ub rows. Unexplained.
- **Jetson:** nothing measured. All of the above is laptop-only.

### Architectural decision required (no option recommended; each needs its deciding experiment)
| option | per-tick cost basis | hard inequalities in MPC? | status | deciding experiment |
|---|---|---|---|---|
| **O1** keep QP-level IPM, add the measured levers (equality projection with per-mode dims; optionally 1e-6) | measured QP solve 35/25: 5.66 ms, 35/50: 12.85 ms (+ projection, to be engineered); RTI tick ≈ QP + ~1.5 ms (**inferred**) | yes | partly measured | implement projection in the SQP layer, then measure the RTI tick and the pendulum B scenario on laptop and Jetson |
| **O2** NLP-level primal-dual interior point (as OCS2 `IpmSolver`, BSD-3): slacks + barrier in the NLP; each Newton step is one Riccati on an LQ without inequality rows | per-iteration cost ≈ the "no inequalities" rows of table A (0.1–0.5 ms projected) plus barrier condensing (**inferred**); about 1 factorization per RTI tick | yes at convergence; strictly interior slacks during iterations | **unmeasured** | prototype on the same synthetic family; compare RTI latency, iterations to converge, constraint satisfaction during RTI, and the closed-loop pendulum B scenario |
| **O3** relaxed-barrier (soft) cones/CoP in the MPC, as OCS2's SQP does; hard enforcement only in the WBC | measured QP 0.09–0.52 ms | **no**, conflicts with PLAN.md §6.4 / the user requirement | measured | needs your explicit decision |
| O4 acados (same HPIPM) | same constrained QP (**inferred**); its default partial condensing measured slower | yes | — | not expected to help |
| O5 smaller problem: N = 25 (measured ≈ 0.45× of N = 50); legs-only MPC (24/25: 4.8 ms tick) | measured | yes | measured | conflicts with the 23-joint primary formulation; documented alternative only |
| O6 GPU (M10) | — | — | unmeasured | after a working CPU controller |
