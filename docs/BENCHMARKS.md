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
- ~~**Poorly conditioned variant:** accepted 7.9% (mostly MinStep). Scaling and preconditioning not yet investigated.~~ **Resolved, and the original reading was wrong.** The sampled QPs were *infeasible*: the absolute x0 perturbation was not scaled with the 10^±1.5 state scaling, and ProxQP reports primal infeasibility on 10/10 of them. Rejecting them was correct. On feasible samples, O1 accepts 96.7–100 % up to stage-Hessian condition ~1e16. See "O1 / O2 / O3 comparison and numerical investigation" below.
- **SPEED on the projected QP:** re-evaluated after projection and scaling (same section). Not reliable (0–100 % depending on conditioning); BALANCE stays the default.
- **"100 % accepted" for feasible cold solves** above came from a single seed. Over 60 distinct seeds the full-QP path fails 2/60 even when well-conditioned (MaxIterations); the projected path accepts 60/60.
- **Jetson:** nothing measured. All of the above is laptop-only.

### Architectural decision required (no option recommended; each needs its deciding experiment)
*Superseded by the measured comparison below (D-017). The O2 row's inferred per-iteration cost ("0.1–0.5 ms + condensing") was about 10× too low: measured O2 iterations cost 1.0–5.8 ms on these problems, dominated by barrier condensing and projection in baseline-ISA Eigen rather than by the Riccati.*
| option | per-tick cost basis | hard inequalities in MPC? | status | deciding experiment |
|---|---|---|---|---|
| **O1** keep QP-level IPM, add the measured levers (equality projection with per-mode dims; optionally 1e-6) | measured QP solve 35/25: 5.66 ms, 35/50: 12.85 ms (+ projection, to be engineered); RTI tick ≈ QP + ~1.5 ms (**inferred**) | yes | partly measured | implement projection in the SQP layer, then measure the RTI tick and the pendulum B scenario on laptop and Jetson |
| **O2** NLP-level primal-dual interior point (as OCS2 `IpmSolver`, BSD-3): slacks + barrier in the NLP; each Newton step is one Riccati on an LQ without inequality rows | per-iteration cost ≈ the "no inequalities" rows of table A (0.1–0.5 ms projected) plus barrier condensing (**inferred**); about 1 factorization per RTI tick | yes at convergence; strictly interior slacks during iterations | **unmeasured** | prototype on the same synthetic family; compare RTI latency, iterations to converge, constraint satisfaction during RTI, and the closed-loop pendulum B scenario |
| **O3** relaxed-barrier (soft) cones/CoP in the MPC, as OCS2's SQP does; hard enforcement only in the WBC | measured QP 0.09–0.52 ms | **no**, conflicts with PLAN.md §6.4 / the user requirement | measured | needs your explicit decision |
| O4 acados (same HPIPM) | same constrained QP (**inferred**); its default partial condensing measured slower | yes | — | not expected to help |
| O5 smaller problem: N = 25 (measured ≈ 0.45× of N = 50); legs-only MPC (24/25: 4.8 ms tick) | measured | yes | measured | conflicts with the 23-joint primary formulation; documented alternative only |
| O6 GPU (M10) | — | — | unmeasured | after a working CPU controller |

## M1 — O1 / O2 / O3 comparison and numerical investigation (2026-12-11, laptop; requested by the owner)
Protocol and decision rule: DECISIONS.md D-017, written before the runs.
- **Setup.** Release, one pinned P-core (CPU 2), HPIPM BALANCE, all tolerances as before.
- **Raw logs.** `docs/benchmark_logs/`, with commit ids in its README.
- **Scope.** Laptop only. The Jetson target (complete MPC P99 < 16 ms at 50 Hz) is **not** assessed.
- **Projection share may not transfer.** The projection and condensing code is Eigen built for the baseline ISA (SSE2; D-007), while HPIPM/BLASFEO uses AVX2 kernels. On the laptop the projection's share is therefore inflated relative to the Riccati. On the Orin both are 128-bit NEON, so the share may differ.

### O1: equality elimination by projection, integrated into the SQP (MATHEMATICS.md §6)
- **What changed.** Inactive rows are removed. Box-u equalities fix their input. Input-dependent general equalities are eliminated by column-pivoted QR, with rank and consistency classification. Primal and dual are recovered, and the unchanged independent KKT check runs on the *full* QP. HPIPM is re-created in place when the reduced dimensions change, with no heap allocation (tested at 35/35 with a moving schedule).
- **Correctness.**
  - Agrees with the full-QP solve and with ProxQP.
  - Exactly dependent rows are dropped and verified.
  - **Nearly dependent rows (noise 1e-8) are now solved and verified.** The full-QP IPM fails on them in every mode (D-012).
  - Inconsistent rows are reported before HPIPM is called.
  - State-equality rows are kept exactly.
  - Soft rows are mapped.
  - SQP-level equivalence on the humanoid-shaped nonlinear problem: same solution and the same number of SQP iterations.

**Warm RTI tick, fixed schedule** (`bench_m1_profile … BP`, commit `c79d4da`; dense equality rows; median / P99 ms):

| nx = nu, N | Full QP | O1 projected | HPIPM solve (Full → O1) | projection + recovery |
|---|---|---|---|---|
| 24, 25 | 4.79 / 7.18 | **2.84 / 3.40** | 4.24 → 1.90 | 0.41 |
| 24, 50 | 11.61 / 16.75 | **5.96 / 8.95** | 10.19 → 3.95 | 0.75 |
| 35, 25 | 11.64 / 17.28 | **6.68 / 7.91** | 10.50 → 4.52 | 1.00 |
| 35, 50 | 26.42 / 35.06 | **15.42 / 21.33** | 23.15 → 10.31 | 1.94 |

The schedule is fixed in this table, so no re-creation occurs. Moving-schedule numbers are in the synthetic comparison below. Full SQP from a perturbed guess: 0.50–0.61× of the full-QP strategy, with the same SQP iteration counts.

### Poorly conditioned QPs: diagnosis (correcting the earlier "7.9 % accepted, open")
`bench_m1_scaling`, cold solves, acceptance judged in original units with the frozen M1 tolerances (stat 1e-6, primal 1e-8, dual 1e-8, comp 1e-6).

**1. The 7.9 % was a benchmark-design error, not a numerical failure.**
- The row came from **one** problem (seed 11) whose x0 was perturbed by 0.01·N(0,1)·(1+|x0|). That perturbation has an absolute floor, while the state boxes of this family are only ~0.002 wide (state scaling 10^±1.5). The sampled QPs were therefore infeasible.
- **ProxQP reports primal infeasibility on 10/10 sampled QPs.**
- On the same problem: unperturbed x0 is accepted (full and projected). A purely relative perturbation gives 96.7 % (full) and **100 % (projected)**.
- HPIPM's MinStep plus our rejection was the correct behaviour. "Never publish an invalid solution" held.

**2. Over 60 distinct seeds per family**, with the frozen tolerances in original units:

| family (24/10 unless noted) | full BALANCE | **projected BALANCE** | stat. residual / rounding floor (projected) | vs ProxQP (projected) |
|---|---|---|---|---|
| well-conditioned | 96.7 % (2 × MaxIterations) | **100 %** | ~10⁴ | 3e-5 |
| cost weights 10^±3, state scale 10^±1.5 | 96.7 % | **100 %** | **≈ 0.9 (at the floor)** | 3e-8 |
| same, 24/25 | 53 % | **96.7 %** | ≈ 1 | — |
| same, 35/25 | 45 % (MaxIterations at 200) | **100 %** | ≈ 0.8 | — |

- **Correction to the earlier report.** The earlier "100 % accepted" for feasible problems came from a single seed. Over distinct seeds, the full-QP path fails occasionally even on well-conditioned problems (2/60), always with MaxIterations.
- **The failures are solver failures of the lb = ub representation**: residuals 10⁹–10¹² above the floor. They are not rounding limits. Projection removes them.

**3. Conditioning sweep** (projected BALANCE, 30 seeds per cell). Acceptance is **100 % at every cost spread e_cost = 1…3**, with median stage-Hessian condition numbers of 1.8e9 … **2.5e16**. Acceptance is also 100 % for every `reg_prim` value tried (default, 1e-10, 1e-8, 1e-6). Regularization has no measurable effect.

**4. Scaling** (structure-preserving modified Ruiz, MATHEMATICS.md §7). It does not improve acceptance in original units and costs 2–3× more IPM iterations:

| variant, poorly conditioned 24/10 | accepted | IPM it (median) |
|---|---|---|
| projected, unscaled | **100 %** | 32 |
| projected, Ruiz 10 iterations | 55 % | 64 |
| projected, 1 Ruiz sweep | 95 % | 50 |
| projected, cost factor only | 28 % | 19 |

**Why it fails (hypothesis, not measured).** HPIPM's tolerances are absolute in scaled units. With factors up to the 10⁴ clamp, a 1e-8 scaled residual would map to ~1e-4…1e-3 in original units. Consistent with this, the rejected scaled solves fail on stationarity and complementarity. Scaling is kept as an option (default off) for later physical problems. It is not a fix here.

**5. SPEED / SPEED_ABS** (re-evaluated after projection and scaling).
- Full-QP SPEED: 0 % everywhere.
- Projected SPEED: 75–82 % on well and moderately conditioned problems; 92–100 % with scaling; 0–8 % poorly conditioned.
- **SPEED_ABS reports `Success` on solutions whose residuals are ~10¹⁵× the rounding floor.** The independent check rejects 100 %.
- Not adopted. BALANCE stays the default.

### O2: experimental NLP-level primal-dual interior point (MATHEMATICS.md §8)
- **Design.** It follows OCS2's `IpmSolver`, studied, re-derived and not copied. OCS2's code needs `ocs2_core`, `ocs2_oc` and catkin, so it was not reused.
- **Each Newton step.** Barrier condensing, then the O1 projection, then **one Riccati and 0 inner IPM iterations** (measured), then an independent check of the step.
- **Acceptance** is identical to the SQP, with feasibility taken from h(x,u).
- **Verified.** Converges to the same solutions as the converged SQP: QP, pendulum, humanoid-shaped nonlinear.
- **Cold iteration counts are high.** The monotone (Fiacco–McCormick) barrier update needs 22–59 Newton iterations where the SQP needs 5–7 iterations (36–67 IPM iterations):

| problem (cold) | O2 Newton iterations | SQP iterations / HPIPM IPM iterations |
|---|---|---|
| small constrained QP | 59 | 1 / 15 |
| pendulum swing-up | 35 | 5 / 36 |
| humanoid-shaped 24/24 N = 12 | 22 | 6 / 67 |

### O3: OCS2-style relaxed barrier reference (`test::RelaxedBarrierOcp`)
Every inequality becomes a relaxed log-barrier cost; equalities stay hard (projected).
- **Parameters.** OCS2 default μ 0.1, δ 5. The same pair is used by legged_control's friction cone and wb_humanoid_mpc's G1 (μ 0.2, δ 5). The sweep adds (1e-2, 0.5) and (1e-3, 0.05).
- **Judging.** Violations are measured on the original problem. Penalty convergence is never reported as feasibility.

### Closed-loop pendulum (`bench_m1_options … P`, commit `c4c3f89`; N 30, dt 0.05 s, 200 ticks, 0.2 N m unmodelled torque)
- **Plant.** RK4 with 10 substeps. Inputs are saturated at |u| ≤ 2 (physical actuator).
- **Columns.**
  - `final err`: angle error at 10 s, mod 2π.
  - `plan ineq`: worst original inequality violation of the *published plans*.
  - `u cmd`: worst commanded input beyond the limit.
  - `rejected`: ticks with no usable solution (previous input held).
- Latency in µs (median / P99).

**A. steady disturbance.** Every option holds the pendulum (final error 0.015–0.017).

| option | median / P99 µs | evals/tick | plan ineq |
|---|---|---|---|
| O1 RTI-1 | 92 / 121 | 3 | 0 |
| O2 RTI-1 (any μ policy) | 39–40 / 43–56 | 3 | 0 |
| O3 RTI-1 (0.1, 5) | 36 / 40 | 3 | 0 |

**B. impulse kick of 1.5 rad/s at t = 1 s.** After the kick the state constraints cannot be met for several ticks: the plant itself violates the wall/ω limits by 0.1 in every run.

| option | final err | rejected | plan ineq | u cmd | median / P99 µs | it/tick |
|---|---|---|---|---|---|---|
| O1 RTI-1 | 2.60 (falls) | 51 | 0.09 | 0 | 217 / 583 | 0.74 |
| O1 RTI-2 | **0.22** | 15 | 0 | 0 | 354 / 531 | 1.79 |
| O1 adaptive (≤ 5) | **0.22** | 15 | 0 | 0 | 880 / 929 | 4.07 |
| O1 converged | **0.22** | 15 | 0 | 0 | 1933 / 2202 | 8.8 |
| **O1 RTI-1 + elastic recovery** | **0.017** | **0** (45 recovered; 43 classified physically infeasible, 2 numerical) | 0.10 (relaxed by design during recovery) | 0 | 97 / 2204 | 1.0 |
| O1 adaptive + elastic recovery | 2.97 (falls) | 0 (15 recovered) | 0.10 | 0 | 523 / 7050 | 3.2 |
| O2 RTI-1 / RTI-3 / adaptive / converged, all four μ policies | 2.14–2.15 (falls) | 0 | 0.006–0.05 | 0.006–0.05 | 39–6318 / 43–6910 | 1–180 |
| O3 RTI-1, all three parameter sets | 2.14–2.16 (falls) | 0 | **26–43** | **26–43 N m (limit 2)** | 36–41 / 42–51 | 1 |

**C. start at π − 0.4** (not holdable: m g l sin 0.4 = 3.8 > u_max).
- Hard O1 with ≥ 2 iterations per tick ends at final error 0.017 after holding the previous input for 46 rejected ticks. **Inferred, trajectory not inspected:** the pendulum fell and was swung up again.
- Elastic recovery, O2 and O3 all end at 2.1–3.0. O2 converged ends in `StepFailure` on 198/200 ticks.
- The final error is a poor discriminator here, because the outcome depends on non-convex global behaviour (falling, re-swing-up) and on the fallback, not on the solver.

**Reading (measured, this problem only).**
- **O2 has the cheapest hard-constrained iteration**: 2.3× faster than O1 on this tiny problem.
- **O2 (ungated) does not survive the kick at any budget or barrier policy, including converged (180 Newton iterations per tick).** It publishes unconverged iterates of an infeasible hard problem. The prototype has no elastic mode.
- **O3 with OCS2-default parameters commands up to 43 N m against a 2 N m limit.** The actuator saturates and the pendulum falls. Penalty parameters tied to physical units must be tuned per constraint, and even the tightest pair tried violates the input limit by 26 N m.
- **Only O1 survives the kick in this run, but the comparison was unequal.** O1 rejected infeasible ticks and held the previous input; O2 published every iterate. A rerun gates O2 the same way (see "Fair-comparison reruns" below). With elastic recovery, O1 RTI-1 survives with zero rejected ticks and classifies each failure as physical or numerical.
- **Adaptive iteration is not uniformly better (measured); the reason is not.** In B, adaptive O1 with recovery fell where RTI-1 with recovery did not. Hypothesis: more iterations converge further on the non-convex elastic problem toward a worse local solution. The adaptive policy must be evaluated on the real problem before it is chosen.
- **Elastic solves are expensive** (exact-ℓ1 rows: 41–66 IPM iterations). Recovery ticks raised O1's P99 to 2.2 ms here.

### Synthetic humanoid-shaped OCPs, contact schedule moving every tick (`bench_m1_options … SC 100`, commit `3803fd7`)
*First run, superseded in part by the fair-comparison reruns below. Two problems with it: this mode flips stance/swing under a warm start with the old pattern, and O2 entered the measured window after only 31 single iterations, not converged. The O1 rows and the infeasibility diagnosis stand. Read "plan ineq" as inequality rows at the nodes only: O1 RTI-1 plans carry dynamics defects up to 0.6.*
- **Problem.** x⁺ = Ax + Bu + b + 0.3 tanh(Mx). 12 wrench inputs with 32 one-sided cone rows; 12 stance equality rows; input boxes; 12 state boxes. The 5-stage stance/swing schedule shifts by one stage per tick, so dimensions change every tick: O1 re-creates HPIPM on **100/100 ticks**, and that cost is included.
- **Variants.**
  - "dense": equality rows on all inputs.
  - "structured": equality rows only on the non-wrench inputs, and wrench inputs at physical magnitude ×100.
- **Ticks.** 100 warm RTI ticks per configuration, each with x_init perturbed by 1 % (relative).
- **Columns.**
  - Latency: median / P99 ms.
  - `plan ineq`: worst original inequality violation of the published plan, from h(x,u).
  - `NLP primal`: residual after the tick (identical definition for O1 and O2).

| configuration | option | median / P99 ms | usable ticks | plan ineq (max) | NLP primal (median) | cold convergence (5 samples) |
|---|---|---|---|---|---|---|
| dense 35/25 | **O1 RTI-1** | **6.9 / 8.2** | 100 | 1e-15 | 3e-2 | 46 ms, 7 SQP it, converged 5/5 |
| | O1 adaptive (≤ 4) | 24.8 / 31.9 | 100 | 9e-16 | 5e-9 | |
| | O2 RTI-1 (keep μ) | 2.4 / 2.8 | 100 | **3.6** | 7.5 | 195 ms, 92 Newton it, 5/5 |
| | O3 RTI-1 (0.1, 5) | 2.8 / 3.3 | 100 | **22** | 0.16 | 74 ms; **plan violation 22** |
| dense 35/50 | **O1 RTI-1** | **18.9 / 22.6** | 100 | 3e-15 | 0.37 | 130 ms, 8 it, 5/5 |
| | O2 RTI-1 | 6.1 / 7.4 | 100 | **7.9** | 24 | 817 ms, 164 it |
| | O3 RTI-1 (0.1, 5) | 6.3 / 7.7 | 100 | **44** | 0.27 | |
| structured 35/25 | **O1 RTI-1** | **10.4 / 16.7** | 100 | 9e-16 | 3e-2 | 37 ms, 6 it, 5/5 |
| | O2 RTI-1 | 2.2 / 2.5 | 100 | **68** | 74 | 135 ms, 67 it |
| | O3 RTI-1 (0.1, 5) | 2.5 / 2.9 | 100 | **110** | 0.13 | |
| structured 35/50 | **O1 RTI-1** | **28.8 / 37.5** | 100 | 2e-15 | 0.43 | 121 ms, 8 it, 5/5 |
| | O2 RTI-1 | 5.3 / 6.2 | 100 | **77** | 89 | 540 ms, 127 it |
| dense 24/25 | O1 RTI-1 | 3.0 / 3.7 | 100 | 2e-15 | 6e-2 | 16 ms, 6 it, 5/5 |
| dense 24/50 | O1 RTI-1 | 7.0 / 29.1 | **80** (20 infeasible QPs) | 4e-15 | 0.24 | 39 ms, 7 it, 5/5 |
| structured 24/25 | O1 RTI-1 | 4.5 / 6.1 | **68** (32 infeasible QPs) | 1e-14 | 7e-2 | 1/5 (4 infeasible first QPs) |
| structured 24/50 | O1 RTI-1 | 11.8 / 46.2 | **54** (46 infeasible QPs) | 6e-13 | 0.28 | 2/5 |

**Diagnosis of the failures** (`m1_options_S_diagnosis.txt`, commit `a1ad13a`).
- **Every O1 QP failure is infeasible.** HPIPM ends in `MinStep`, and **ProxQP independently reports primal infeasibility on 32/32 (structured 24/25) and 20/20 (dense 24/50) failing QPs.** The hard-constrained linearization after a schedule shift is genuinely infeasible, and it is correctly not published.
- Plausible reason for the structured 24-state case (inferred, not verified): its 12 stance equalities fully determine the 12 non-wrench inputs, which also carry hard boxes. The elastic recovery tested on the pendulum is the mechanism for these ticks; it was not part of this synthetic run.
- **O2's plans barely move after a schedule change.** The accepted primal step per tick has a median of **4e-7 to 6e-4** (three O2 variants), and it is always equal to the fraction-to-boundary bound. Newly active constraints start with small slacks, and slack positivity truncates the whole primal step.
  - This is the known difficulty of warm-starting interior-point methods, now visible at the NLP level.
  - It explains O2's large residuals and plan violations in RTI.
  - Adaptive iterations (≤ 4) do not fix it.
  - It is not fixed in the prototype.
- **O2 cold convergence on the structured (×100) variants ends in `StepFailure`.** The relative Newton-step check fails on 4–5 of 5 samples. Not investigated further.

**Evaluation cost.** Evaluation is 5–9 % of an O1 tick and 21–26 % of an O2 tick on these problems.
- O1 RTI-1 uses 3 evaluations per tick: 1 with derivatives at the start, 1 line-search value evaluation, 1 with derivatives at the end. O2 uses the same.
- **Inferred transfer** (not measured): the Pinocchio kernels of one MPC stage take ~10 µs median on the laptop (M0 "MPC stage bundle"). A derivative evaluation would therefore cost ≥ N × 10 µs plus chain-rule assembly (unmeasured), i.e. ≥ 0.5 ms at N = 50, for every option alike.

**Poorly conditioned nonlinear family** (cost weights 10^±3, state scale 10^±1.5; 24/25; 8 seeds; cold).
- **None of O1, O2 or O3 converges** to the absolute NLP tolerances within 100 / 200 iterations. Rerun with status counts (`m1_options_C2.txt`):
  - O1: **QpFailure 8/8**. These QPs were not classified: dense ProxQP took minutes per QP on this family, so the verdict was disabled.
  - O2: iteration limit 8/8.
  - O3: iteration limit 7/8 and QpFailure 1/8.
- Original violations: O1 ≤ 2.3e-3, O2 ≤ 2.1e-2, O3 ≤ 7.9e2.
- The QP-level result above (O1 accepts 100 % of the QPs) does not carry over to NLP convergence with absolute tolerances. **Open**; not investigated further.

### Fair-comparison reruns (after review; commit `97fbf49`, logs `m1_options_P2/F/S2/C2`)
Three changes from the first run:
1. **Gated O2 in the pendulum.** O2 publishes a plan only if its inequality and equality violation at the iterate (from h(x,u)) is ≤ 1e-6; otherwise the tick is rejected and the input held, which is the same fallback O1 gets.
2. **Converged RTI initialization.** Every RTI controller first converges with its own solver, O2 slacks and duals included.
3. **Fixed-schedule synthetic mode** added. Dynamics defects are now reported beside every latency, together with a measured per-tick breakdown.

**Pendulum B (kick).** Median / P99 µs; "defect" is the worst dynamics defect of the published plans, in rad or rad/s.

| option | final err | rejected | defect | latency |
|---|---|---|---|---|
| O1 RTI-2 | **0.22** | 15 | 0.045 | 347 / 518 |
| O1 RTI-1 + elastic recovery | **0.017** | 0 (45 recovered) | 0.48 | 95 / 2148 |
| **O2 gated RTI-10 (keep μ)** | **0.22** | 28 | 0.47 | 312 / **324** |
| O2 gated RTI-1 / RTI-3 (keep μ) | 2.56 / 2.66 | 42 / 62 | ~0.5 | 39 / 44, 99 / 105 |
| O2 gated, fixed μ = 1e-4, RTI-1 / 3 / 10 | 2.5–2.8 | 26–133 | ~0.5–0.6 | 38–312 / 41–382 |
| O2 gated converged | 1.25 | 148 | 0.47 | 67 / 6925 |

- At matched outcome (final error 0.22), **gated O2 RTI-10 is 1.6× faster in P99 than O1 RTI-2** (324 vs 518 µs).
- No other O2 setting survives. Elastic-recovery O1 has a far better outcome (0.017) but a far worse P99, dominated by recovery ticks.
- In scenario A every option holds. O2 RTI-1 runs at 38 / 49 µs against O1 RTI-1 at 110 / 149 µs.

**Synthetic, FIXED schedule, x_init perturbed 1 % per tick** (`m1_options_FC.txt`; median / P99 ms):

| configuration | O1 RTI-1: latency, defect max, ineq max | O2 RTI-1 (keep μ): latency, defect max, **ineq max**, step | O3 RTI-1 (0.1, 5): latency, ineq max |
|---|---|---|---|
| dense 24/25 | 2.8 / 3.4, 5e-4, 1e-15 | 1.1 / 1.4, 5e-4, **2.2e-3**, 0.18 | 1.3 / 1.6, 29 |
| dense 35/25 | 6.5 / 8.4, 3e-4, 1e-15 | 2.4 / 3.0, 1.7e-3, **2.5e-3**, 0.51 | 2.8 / 3.4, 22 |
| dense 35/50 | 15.3 / 19.8, 3e-4, 1e-15 | 5.9 / 6.8, 1.4e-3, **2.9e-3**, 0.49 | 5.9 / 7.4, 40 |
| structured 35/25 | 6.1 / 7.2, 2e-4, 7e-16 | 2.2 / 2.7, 1.1e-3, **0.16**, 0.54 | 2.5 / 2.9, 8.1 |
| structured 35/50 | 14.7 / 16.5, 2e-4, 9e-16 | 5.1 / 5.8, 1.5e-3, **0.054**, 0.39 | 5.4 / 6.2, 8.7 |
| structured 24/25, 24/50 | 28 % / 37 % usable (the rest ProxQP-infeasible QPs) | 1.0 / 1.1, 2.2 / 2.7, ineq 2.4e-3 / 0.16 | |

- With a fixed schedule and a converged start, **O2 RTI-1 is 2.4–2.9× faster per tick than O1 RTI-1**.
- O2's steps are healthy (median 0.18–0.54).
- But its plans **violate the original inequalities by 2e-3 to 0.16**. O1's plans violate them by ~1e-15 at the nodes. Neither has *physical* feasibility established; see the decision below.
- O1 adaptive (≤ 4 iterations) reduces the defects to ~1e-7 at about 3× the latency: 35/25 P99 20.9 ms.

**Synthetic, MOVING schedule, converged start** (`m1_options_S2.txt`, 35/35). The O2 behaviour of the first run is confirmed: after schedule changes its steps stay at 1e-5 to 1e-3 per tick, and its plans violate inequalities by 3.6–77 and equalities by 8–87, at 2.1–5.8 ms per tick.
- O1 RTI-1: dense 35/25 at 7.0 / 10.5 ms with defect ≤ 0.06; 35/50 at 18.4 / 22.5 ms with defect ≤ 0.61. Structured: 10.2 / 13.1 and 28.0 / 31.8 ms.
- O1 adaptive: defects ~1e-7, at 2.5–3.5× the latency.

**Where the time goes** (fixed schedule, dense 35/50, median µs per tick, measured):

| | eval | linearize | condense | projection | HPIPM | KKT / step check | residuals | other | total |
|---|---|---|---|---|---|---|---|---|---|
| O1 RTI-1 | 1493 (10 %) | 505 | — | 1752 (11 %) | **10096 (66 %)** | 353 | 219 | ~900 | 15308 |
| O2 RTI-1 | 1399 (24 %) | 563 | 650 (11 %) | **1484 (25 %)** | 389 (7 %) | 364 | 420 | ~650 | 5918 |

O2's cost is dominated by stage-wise work: evaluation, projection, condensing, linearization, step and checks, about 85 %. All of it is independent across stages; only the Riccati inside HPIPM is sequential. **Inferred, not measured:** this makes O2's per-iteration work a better target for multithreading and later GPU batching than O1's nested IPM, which is 66 % sequential Riccati iterations. Measured parallel speedups do not exist yet.

### Decision status (rule D-017, read literally; owner guidance of 2026-12-12)
- **The literal D-017 rule gives no clear winner.**
  - The plant violates the pendulum limits by 0.1 in every kick run, so nobody meets the "no plant violation" condition.
  - At matched outcome, O2's P99 advantage is 1.6× (pendulum kick), below the 2× threshold.
- **Owner guidance:** a 1.6× edge at comparable closed-loop performance can still matter, especially on the Jetson, and neither solver has demonstrated physical feasibility.
  - O1's RTI defects reach 0.06–0.6 (moving schedule) and 3e-4 (fixed).
  - O2's inequality violations reach 2e-3…0.16 (fixed schedule), and are large after schedule changes.
  - Both must be evaluated in physical units on the real robot formulation.
- **Next:** the minimal G1 centroidal standing problem (full 23-joint model, Pinocchio centroidal dynamics, two 6D contact wrenches, friction/CoP rows, stance equalities, URDF limits, N = 25), comparing O1 (baseline), O2 (experimental performance candidate) and O3 (reference). Synthetic experiments stop here.
- **Known O2 weaknesses to watch on the robot problem** (measured above):
  - truncated steps after contact-schedule changes;
  - small but nonzero inequality violations in RTI;
  - no elastic mode.

## G1 standing comparison: O1 / O2 / O3 on the minimal kinematic-centroidal problem (2026-12-13, laptop)
**Setup**
- **Problem:** MATHEMATICS §9 and D-019:
  - full 23-joint G1 rev_1_0 (32.11 kg), N = 25, dt = 0.02 s;
  - two 6D sole wrenches with 16-row cones (μ = 0.6, pyramid μ/√2; sole 0.145 × 0.043 m);
  - stabilized stance rows, K_c = 10 s⁻¹;
  - URDF joint position limits (hard) and velocity limits;
  - swing-foot tracking cost.
- **Plant:** the same centroidal model with 10 Euler substeps and the input held (D-019 deviation 2). **No MuJoCo, no WBC.**
- **Gate:** D-020 with amendment 1.
- **Rejection policies:**
  - *Default:* a rejected tick applies the previous plan's shifted input and re-seeds the guess at the measured state.
  - *Part K, "keep":* the same applied input, but the solver iterate is kept and shifted; O2 also calls `resetDuals()`.
- **Solve time is not fed back to the plant.** The plan is applied as if computed instantly, so any row whose P99 exceeds the 20 ms period is not a real-time result.
- **Hardware:** laptop CPU 2 pinned, governor and EPP `performance`, AC power, Release build, gcc 11.4, kernel 7.1.1.
- **Log:** `benchmark_logs/g1_standing_160735b.txt`, commit `160735b`. **The Jetson is unmeasured; every latency here is preliminary.**

**Invalid runs, not used.**
- The first run had stale Jacobian columns in the judge (fixed in `1b27294`).
- The second run's push and step tables came from a gate that tested sole velocity instead of the stance-row residual (D-020 amendment 1). That log is kept as `g1_standing_1b27294_gate_defect.txt`.

### 1. Cold start
Base offset (2, 1) cm and CoM velocity 0.1 m/s, from the standing reference trajectory.

| option | status | iterations | time | NLP stationarity | gate |
|---|---|---|---|---|---|
| O1 | IterationLimit | 100 | 699 ms | 5.6e-6 (plateau; primal 3e-15) | pass |
| O2 | Converged | 223 | 851 ms | 2.9e-7 | pass |
| O3, transplanted (wb) | IterationLimit | 100 | 357 ms | 3.2e-3 | pass (CoP margin 0.4 mm) |
| O3, rescaled | Converged | 13 | 45 ms | 4.0e-7 | pass (CoP margin 16.9 mm) |

The rescaled O3 converges to its *relaxed* problem, which is a different problem from the one O1 and O2 solve.

### 2 and 10. Warm-started latency per MPC tick: median / P99 / max, ms
The "push" columns are the scenarios with a recoverable push (x +0.3, y +0.3). Everything includes derivative evaluation.

| option | quiet standing | push x +0.3 | push y +0.3 | step in place | step, transition window P99 |
|---|---|---|---|---|---|
| O1 converged (≤ 50 it, reference) | 5.9 / 7.2 / 7.3 | 10.7 / 84.5 / 108 | 10.3 / 69.6 / 82.8 | 15.7 / 289 / 337 | 289 |
| **O1 RTI-1 full step** | 6.1 / 7.6 / 7.8 | 6.1 / 12.0 / 12.3 | 6.3 / 10.4 / 10.6 | 6.5 / 8.4 / 8.4 | 8.4 |
| O1 RTI-1 (line search) | 6.8 / 8.1 / 8.4 | 6.2 / 9.0 / 9.1 | 6.7 / 9.5 / 9.6 | 6.5 / 9.0 / 9.1 | 9.1 |
| O1 RTI-2 | 5.9 / 6.9 / 7.1 | 11.1 / 15.8 / 16.4 | 10.4 / 17.4 / 17.5 | 11.3 / 15.4 / 16.0 | 16.0 |
| O1 adaptive ≤ 4 | 6.7 / 8.1 / 8.4 | 6.6 / 30.4 / 30.8 | 6.2 / 32.7 / 32.8 | 10.8 / 30.3 / 30.8 | 30.8 |
| O2, 1 iteration | 5.4 / 6.5 / 6.8 | lost | lost | 5.3 / 6.2 / 6.2 | 6.2 |
| O2, 3 iterations | 8.7 / 10.9 / 11.1 | lost | lost | 11.9 / 14.2 / 14.6 | 14.6 |
| O2, 10 iterations | 8.5 / 10.7 / 10.9 | lost | lost | 12.2 / 42.8 / 43.4 | 43.3 |
| O3 RTI-1, transplanted | lost at tick 0 | lost | lost | lost | — |
| O3 RTI-1, rescaled | 5.0 / 5.7 / 5.9 | lost | lost | 5.2 / 6.0 / 6.0 | 6.0 |
| O3 RTI-1 full step, rescaled | 5.2 / 6.7 / 6.7 | lost | lost | 5.2 / 6.3 / 6.6 | 6.6 |

"Lost" means 10 consecutive rejected plans; for O2 and O3 this happens at the push tick.

**Median per-tick phases in quiet standing, µs**

| option | eval | linearize | project | condense | HPIPM | pack+recover | checks | line search |
|---|---|---|---|---|---|---|---|---|
| O1 RTI-1 full step | 2100 | 656 | 1076 | — | 1759 | 255 | 236 | 34 |
| O2, 1 iteration | 2230 | 694 | 1026 | 605 | 169 | 184 | 434 | 68 |
| O3 rescaled | 2929 | 629 | 888 | — | 154 | 130 | 193 | 25 |

- **Derivative evaluation is the largest single cost for every option**, at 34–59 %.
- O1's HPIPM interior-point solve is 29 % of its tick, which is why O2's per-tick advantage on this problem is only 1.13× (median) and 1.17× (P99) in quiet standing. On the synthetic problems it was 2.4–2.9×.
- O3's evaluation includes the test-support barrier decorator, which is unoptimized.

### 3. Nonlinear dynamics defects of published plans: maxima over the full horizon
| option | step in place: h̄ (m/s), base position (mm), base orientation (mrad), joints (mrad) | push x +0.3: h̄, position, orientation |
|---|---|---|
| O1 RTI-1 full step | 4.8e-15, 0.46, 0.82, 0 | 2.2e-15, 0.26, 0.10 |
| O1 RTI-1 (line search) | 2.6e-2, 0.29, 2.28, **14.8** | 3.3e-15, 0.48, 0.14 |
| O1 RTI-2 | 3.2e-12, 0.13, 0.21, 0 | 4.1e-17, 0.06, 0.03 |
| O2, 1 iteration | 7.0e-2, 4.31, 5.47, **31.7** | lost |
| O3 RTI-1, rescaled | 2.6e-2, 0.28, 2.43, **15.9** | lost |
| O3 RTI-1 full step, rescaled | 5.6e-17, 0.47, 0.80, 0 | lost |

- On stages 0–2, in the recoverable scenarios, every option's base-position defect is ≤ 0.33 mm and its joint defect is 0. In the excluded x +0.6 push, O1 full step reaches 30 mm.
- **A partial first step leaves large joint defects later in the horizon.** This happens with the merit backtrack, and in O2's fraction-to-boundary step.

### 4. Contact residuals
- **Published plans, stage-0 stance rows |J v + K_c e|** (recoverable scenarios):
  - O1 full step: ≤ 8.0e-5 m/s and 3.9e-5 rad/s;
  - O1 RTI-2 and adaptive: ≤ 3e-7 m/s;
  - O2 in the step scenario: up to 2.1e-3 m/s and 8.9e-3 rad/s;
  - rescaled O3: ≤ 2.7e-4 m/s and 1.7e-3 rad/s.
- **Plant sole drift from the anchor** (a ZOH plant artifact: 2.9 mm with 10 substeps, 0.25 mm with 1; part D):
  - push x +0.3: 4.7–6.0 mm;
  - push y +0.3: 2.9–6.0 mm;
  - step: 7.3–8.5 mm, of which 5.7–6.7 mm after touchdown.
- **Commanded corrective sole velocity** K_c e: up to 60 mm/s (pushes) and 85 mm/s (step).

### 5. Contact wrench feasibility, published plans, stages 0–2
- **Cone violation** (U w; N or N m):
  - O1: ≤ 3e-13;
  - O2: ≤ 1.3e-2 in the step scenario;
  - O3: the RTI iterate violates by more than 1 N after the push, so it was rejected. In part R it reaches 0.82 N; converged, it reaches 0.
- **CoP:** O1 and O2 put the CoP on the conservative sole rectangle (margin 0.0 mm) during the push and the single-support phase. The rescaled O3 keeps 5.6–7.3 mm of margin in the step, which is the barrier's effect.
- **Friction:** use reaches 0.71 in the x push (one pyramid face saturated) and 1.00 in the y push. The y-push maxima coincide with a nearly unloaded stance foot (5–6 ticks with f_z ≤ 1e-9 N), where the ratio has little physical meaning. The cone rows force f_t = 0 and τ = 0 at f_z = 0.

### 6. Joint limits
- **Published plans:** 0 violation of joint position and velocity limits for every option.
- **Plant:** the minimum joint margin is 0.135 rad (step) and 0.228 rad (y push).

### 7. Disturbance recovery (centroidal plant)
**Scenario status**
- **x +0.6 m/s is not used to compare solvers.** It needs a step: the capture offset is 158 mm against a support margin of 83 mm. The converged reference becomes QP-infeasible at t = 0.60 s, confirmed by ProxQP.
- **x +0.3 m/s:** every O1 variant recovers. CoM excursion is 35.2 mm for the reference and 35.2–41.6 mm for the RTI variants; final CoM speed is 0.
- **y +0.3 m/s:** every O1 variant recovers. Excursion is 19.8–24.9 mm.
- **O2 and both O3 variants are lost in both recoverable pushes under the default policy.** Under the keep policy (part K, `g1_keep_a76e5a5.txt`), see the table below.

**Recoverable pushes under the keep policy (part K)**

| option | push x +0.3 | push y +0.3 |
|---|---|---|
| O1 RTI-1 (line search) | recovers: 1 rejection, excursion 41.5 mm, P99 10.2 ms; published stance residual ≤ 5.0e-3 m/s | recovers: 1 rejection, 24.9 mm, P99 9.0 ms; ≤ 7.0e-3 m/s |
| O2, 1 and 3 iterations | lost at the push | lost at the push |
| O2, 10 iterations | lost at t = 1.32 s after 18 rejections and 185 mm excursion | recovers: 3 rejections, 35.6 mm, **P99 46.5 ms** (> 20 ms period) |
| O3 RTI-1, rescaled | lost at the push | lost at the push |
| O3 RTI-1 full step, rescaled | recovers: 3 rejections, 52.8 mm, P99 6.3 ms; published stance residual ≤ 2.8e-3 m/s | lost at the push (cone) |

Keeping the iterate lets O1 RTI-1 publish plans with larger stance residuals (≤ 7e-3 m/s) than re-seeding does (≤ 8e-5 m/s), though still within the gate.

**Push tick, iterations to the first publishable plan** (part R; each call continues from the previous iterate)

| option | push y +0.3 | push x +0.3 | what fails before |
|---|---|---|---|
| O1 | 2 | 2 | iteration 1 backtracks to α = 0.5 and leaves a 0.15 m/s stage-0 stance residual; the full step removes it |
| O2, warm (μ ≈ 1e-9 kept) | 265 | 239 | fraction-to-boundary α = 1e-3…1e-6; stance residual 0.25 → 0.0096 m/s |
| O2, `resetDuals()` at the push (μ₀ = 1e-2) | 18 | 31 | α = 0.02–0.16; re-initialized slacks sit near the boundary |
| O3, rescaled | 4 | 5 | partial steps (α 0.25–0.5); cone violation up to 0.82 N |

### 8. Policy rejection frequency (rejected / ticks)
| option | quiet | push x +0.3 | push y +0.3 | step |
|---|---|---|---|---|
| O1 RTI-1 full step | 0/100 | 0/150 | 0/150 | 0/125 |
| O1 RTI-1 (line search) | 0 | 1 | 1 | 0 |
| O1 RTI-2, adaptive | 0 | 0 | 0 | 0 |
| O2 (1 / 3 / 10 iterations) | 0 | lost (keep policy: lost / lost / lost) | lost (keep: lost / lost / 3) | 3 / 3 / 1 (all in the transition window) |
| O3, rescaled (line search / full step) | 0 / 0 | lost (keep policy: lost / 3) | lost (keep: lost / lost) | 0 / 0 |

### 9. Contact transitions (left step, 1.0–1.4 s)
- **O1 RTI-1 full step:** 0 rejections; transition-window P99 8.4 ms; full-horizon defects ≤ 0.46 mm and 0.82 mrad.
- **O2:** rejects 1–3 plans at the transitions (stage-0 stance residual > 1 cm/s). Its published plans there carry residuals up to 2.1e-3 m/s.
- **Rescaled O3:** 0 rejections, with more CoP margin.

### Parallelization (measured: evaluation only; the rest inferred)
**Measured.** Evaluating all 26 stages with derivatives (Pinocchio, one `pinocchio::Data` per stage, threads on distinct P-cores; bench only): 848 µs serial, 1.85× on 2 threads, 3.13× on 4.

**Inferred, not measured.** Stage-local phases:
- In O2: evaluation, linearization, projection and recovery, condensing, and checks. Each loop body reads stage k data only (`equality_projection.cpp`, `NlpIpmSolver::condense`). The only sequential part is one Riccati solve (169 µs).
- In O1: the same, except that the HPIPM interior-point solve (1759 µs) is sequential.

Assuming every stage-local phase reaches the measured 3.13× on 4 threads:
- O1 full step: 6.1 → 3.2 ms (1.9×), bounded at 3.5× by HPIPM;
- O2, 1 iteration: 5.4 → 1.9 ms (2.9×), bounded at about 32×;
- O3, rescaled: 5.0 → 1.7 ms (2.9×).

O2's structure is therefore the better GPU or many-core target. Its algorithmic weakness after disturbances (above) comes first.

### Open
- **Heap allocations:** 411 per tick, in every option, all from problem evaluation. Not yet allocation-free.
- **O1 cold start** plateaus at stationarity 5.6e-6 (100 iterations).
- **No MuJoCo agreement** test or WBC yet, so recovery numbers are model-based only.
- **The μ = 0.4 sensitivity check listed in D-019 was not run.**
- **The Jetson is unmeasured.**

## M2 — Pinocchio vs MuJoCo model agreement (2026-12-13, laptop)
**Setup**
- **Models:** the G1 rev_1_0 URDF (Pinocchio) and MJCF (MuJoCo 3.17.0), both byte-identical to upstream.
- **Test:** `tests/humanoid_mujoco/test_model_agreement.cpp`, at 1000 seeded random states: base pose uniform on SE(3) within a box, joints uniform within the URDF limits, base 0.5 m/s and 1 rad/s, joints 2 rad/s.
- **Method:** joints and bodies matched by name. Conventions as in MATHEMATICS §10.
- **Log:** `benchmark_logs/m2_model_agreement.txt`.

**Tolerances** are about 5–10× the measured floor. The floor is set by the MJCF's printed precision: body quaternions to 6 significant digits, positions to 1e-6 m, ranges to 4–5 decimals. For the inertia-dependent quantities it is set by the 1 g mass assignment below.

| quantity | worst over 1000 states | tolerance |
|---|---|---|
| joint/actuator mapping by name | one-to-one; MJCF order equals Pinocchio order; unit gears | exact |
| joint limits (MJCF range vs URDF) | 2.05e-6 rad (0.5236 vs π/6 rounding) | 1e-5 rad |
| effort limits (actfrcrange vs URDF effort) | 0 | 1e-12 |
| velocity limits | **MJCF has none**; the URDF is the only source | — |
| converter round trip | 1.2e-15 | 1e-14 |
| velocity convention (mj_integratePos vs pinocchio::integrate, dt 1e-6 s) | 2.1e-6 (rate units; O(dt)) | 1e-5 |
| total mass | 7.2e-7 kg | 2e-6 kg |
| per-body mass, CoM, inertia (body frame) | all bodies except pelvis and torso: ≤ 1e-6 kg, ≤ 1e-6 m, ≤ 1e-5 relative | 2e-6 kg, 2e-6 m, 2e-5 |
| pelvis / torso mass | +1.000e-3 / −1.000e-3 kg (explained below) | pinned to ±1e-3 ± 2e-6 |
| body origins / rotations / joint axes (world) | 4.5e-7 m / 2.1e-6 / 1.5e-6 | 2e-6 m / 1e-5 / 1e-5 |
| whole-body CoM | 2.6e-7 m | 2e-6 m |
| mass matrix M (relative to max entry) | 2.5e-7 | 2e-6 |
| bias b(q, v) (relative to max entry) | 6.7e-7 | 5e-6 |
| generalized gravity | 3.0e-7 | 2e-6 |
| centroidal momentum: linear / angular (relative) | 1.2e-5 (3e-5 kg m/s) / 3.4e-6 | 5e-5 / 2e-5 |
| actuator → generalized force (sign, DoF) | 0 | 1e-12 |
| forward dynamics v̇ (no contact or limits; random torques ≤ 0.9 effort) | 2.0e-6 relative | 1e-5 |
| IMU sites vs URDF IMU links (pelvis, torso) | 2.2e-16 m, 1.7e-15 | 2e-6 m, 1e-5 |
| sole frame vs foot spheres | x centre, sole plane z = sphere bottom: exact | 1e-12 |

**Explained discrepancies**
- **1 g mass assignment.** The URDF fixes `pelvis_contour_link` (0.001 kg) to the pelvis, so Pinocchio's merged pelvis is 3.814 kg. The upstream MJCF has pelvis 3.813 kg and torso 7.818 kg, whereas Pinocchio's torso is 6.78 + head 1.036 + logo 0.001 = 7.817 kg. The gram has therefore moved from pelvis to torso, and the totals agree.
  - Effects: per-body CoM 2–3e-5 m and inertia 5e-4 relative on those two bodies; whole-body CoM 2.6e-7 m.
  - Physically negligible. The test pins it, so any other change fails.
- **Joint ranges** in the MJCF are rounded to 4–5 decimals.

**Plant facts recorded for M3** (MJCF defaults; nothing is overridden yet)
- timestep 0.002 s, Euler integrator, pyramidal friction cone, condim 3;
- foot and floor friction (1, 0.005, 1e-4), so the plant's sliding μ is **1.0**, above the MPC's assumed 0.6 (D-019);
- 4 spheres (r = 5 mm) per foot at x ∈ {−0.05, 0.12}, y = ±0.025 (heel) and ±0.03 (toe), z = −0.03;
- no armature, no joint damping.

## M3 — MuJoCo runtime (2026-12-13, laptop)
**Real-time factor, headless** (`build/release/apps/g1_sim`; Release; CPU not pinned):
- 1 ms physics step and 500 Hz commands with the PD stance fixture;
- 45.8× for 5 s and 49.5× for 3 s with a push. The M3 target is ≥ 5×.
- Includes ground-truth extraction every control tick.

**PD stance fixture** (kp 300, kd 5 on all joints, armature 0.01; `test_simulator`):
- *After 5 s:* base height 0.7691 m (start 0.7731), tilt 0.0147 rad, base speed 4.3e-3 m/s.
- *Normal forces:* 157.6 + 157.4 N = 315.0 N = m g. Contacts 4 + 4 spheres.
- *Push:* 80 N for 0.1 s on the pelvis is absorbed.

**Finding (D-025).** Without armature the explicit motor PD is numerically unstable on the light distal joints.
- kp 300 and kd 5 fall at Δt = 0.5 ms, and sit in a 25 N m torque limit cycle at 1 ms.
- With 0.01 kg m² the stance is stable at 0.5, 1 and 2 ms, with max torque 8.3 N m.
- Separately, kp 150 on all joints falls with armature too: the chain's toppling stiffness about the ankles falls below m g h ≈ 214 N m/rad. That is physics, not numerics.

**External wrench test.** In free fall, the CoM velocity change after 0.1 s matches (g + F/m) T within one physics step.

## M4 — whole-body controller in MuJoCo (2026-12-13, laptop; GROUND-TRUTH state)
> **Superseded by "M4 final" below** for contact_kp and stepping: this first table used contact_kp = 0, and step in place fell. It is kept as the record.
**Setup**
- **Plant:** `apps/g1_sim --controller wbc --demo D` with the M3 plant (1 ms physics, armature 0.01, μ 1.0).
- **Control:** 500 Hz pure feed-forward torque (kp = kd = 0). Ground-truth q and v (no estimator yet). No delays.
- **Configs:** `config/wbc.conf` (hierarchical) and `config/wbc_weighted.conf` (weighted: same tasks and gains, relative weights).
- **Build:** Release, CPU not pinned.
- **Log:** `benchmark_logs/m4_wbc_matrix.txt`.
- **Verification:** every usable tick passes the controller's independent checks (dynamics residual ≤ 1e-6 relative; measured ≤ 5e-14).

**Demonstrations, hierarchical WBC with HPIPM dense** (levels: 1 CoM; 2 pelvis orientation; 3 swing foot, arms; 4 posture, angular-momentum damping, torque)

| demo | failures / fallback ticks | max CoM tracking error | max applied τ/τ_max | WBC latency median / P95 / P99 / max |
|---|---|---|---|---|
| stand 5 s | 0 / 0 | < 0.05 mm | 0.07 | 198 / 226 / 331 / 542 µs |
| squat 8 cm, 4 s period | 0 / 0 | < 0.05 mm | 0.15 | 190 / 217 / 237 / 813 µs |
| forward shift ±3 cm | 0 / 0 | 1.7 mm | 0.18 | 196 / 226 / 246 / 542 µs |
| lateral shift ±7 cm | 0 / 0 | 4.1 mm | 0.26 | 193 / 229 / 255 / 1455 µs |
| arm motion while standing | 0 / 0 | < 0.05 mm | 0.13 | 196 / 237 / 258 / 494 µs |
| single-leg balance (4 s on one foot) | 0 / 0 | 6.1 mm | **1.00 (arms at limit, 343 ticks)** | 209 / 305 / **1321 / 2362** µs |
| step in place | **falls** (stepping unresolved; see PROGRESS) | — | — | — |

**Weighted WBC with HPIPM** (`wbc_weighted.conf`)

| demo | failures | max CoM error | max τ/τ_max | latency median / P99 / max |
|---|---|---|---|---|
| stand | 0 | 0.5 mm | 0.08 | 119 / 150 / 271 µs |
| squat | 0 | 7.9 mm | 0.15 | 116 / 153 / 460 µs |
| forward shift | 0 | 2.0 mm | 0.18 | 124 / 155 / 362 µs |
| lateral shift | 0 | 4.4 mm | 0.18 | 125 / 170 / 383 µs |
| arms | 0 | 1.1 mm | 0.13 | 119 / 157 / 453 µs |
| single-leg balance | 0 | 6.2 mm | 0.32 | 99 / 166 / 354 µs |

Run with the hierarchical weights (all equal to 1), weighted mode loses the CoM: 7.8 cm error in the squat, and single-leg balance falls. That run is in the log; it was an unfair comparison.

**Backend choice (measured on the actual WBC): HPIPM dense.**
- **ProxQP in hierarchical mode fails on almost every tick.** The degenerate reduced level QPs drive it to its iteration cap, with latency from milliseconds to seconds; the fallback keeps the robot standing.
- **ProxQP in weighted mode** (one QP) matches HPIPM in both results and latency (median 111–121 µs).
- **Fairness caveat (PLAN §6.7).** ProxQP is baseline-ISA Eigen, HPIPM uses AVX2 BLASFEO. The hierarchical result is a convergence failure, not a speed difference.

**Hierarchical vs weighted (measured)**
- **Hierarchy** meets the level-1 CoM to the limits of the hardware. In single support it drives the arms to their torque limits and costs more solver time (P99 1.3 ms).
- **Weighted** trades millimetres of CoM accuracy for lower effort and latency (P99 ≤ 170 µs). The operational baseline is weighted, or hierarchical where strict priority is required. Both pass the double-support and single-leg demos.

**Latency.**
- Medians are 0.1–0.2 ms against the 2 ms period.
- Hierarchical maxima reach 2.36 ms in single-leg, which exceeds the period. With zero command delay this is not yet a real-time result: lockstep simulation does not feed latency back.
- The Jetson is unmeasured.

## M4 interim — contact position stabilization with settled anchors (2026-12-13) — SUPERSEDED
> **Invalid as a final result. Use "M4 final (corrected)" below.**
> - The hierarchical rows here had the arms striking the body: up to 6277 contact-ticks of hand on hip and of shoulder on torso. The telemetry did not measure non-foot contacts, so the claim "no non-foot plant contact" was wrong.
> - The weighted "step in place" row **never stepped**: it stood on one foot from 3.9 s with the swing foot hovering about 4 mm up. Touchdowns were not counted.
> - The push rows for the hierarchical mode are affected by the same collisions.
**Changes from the first M4 table**
- contact_kp = 100. The stance anchors are re-captured at t = 0.5 s on the settled, loaded feet, and touchdown anchors are terrain footholds (D-030).
- Everything else as above.
- Log: `benchmark_logs/m4_wbc_final.txt`.
- Ground-truth state, no delays, Release laptop.

| demo | hierarchical: failures, CoM error, max τ/τ_max, latency median / P95 / P99 / max | weighted (`wbc_weighted.conf`): same |
|---|---|---|
| stand 5 s | 0, 0.8 mm, 0.07, 176 / 208 / 245 / 447 µs | 0, 0.6 mm, 0.08, 134 / 166 / 200 / 404 µs |
| squat 8 cm | 0, 0.8 mm, 0.15, 182 / 206 / 232 / 643 µs | 0, 7.9 mm, 0.15, 133 / 153 / 168 / 319 µs |
| forward shift ±3 cm | 0, 1.7 mm, 0.18, 177 / 214 / 233 / 640 µs | 0, 2.0 mm, 0.18, 132 / 151 / 171 / 537 µs |
| lateral shift ±7 cm | 0, 4.1 mm, 0.26, 217 / 249 / 279 / 677 µs | 0, 4.4 mm, 0.18, 152 / 183 / 200 / 437 µs |
| arm motion | 0, 0.8 mm, 0.13, 206 / 240 / 259 / 373 µs | 0, 1.1 mm, 0.13, 133 / 154 / 168 / 629 µs |
| single-leg balance, 4 s | 0, 2.9 mm, **1.00 (arms)**, 195 / 259 / 1052 / 2081 µs | 0, 6.2 mm, 0.31, 115 / 171 / 199 / 375 µs |
| step in place, 30 s, 8 steps | 0, 3.2 mm, **1.00 (arms)**, 262 / **1652 / 2180 / 2866** µs | 0, 6.2 mm, 0.32, 110 / 149 / 172 / 391 µs |

Stepping (hierarchical, 30 s, 8 touchdowns):
- maximum pelvis orientation error 0.096 rad, in the weight-shift phases;
- no non-foot plant contact;
- arms at their torque limit on 78 ticks during shifts.

The 1025 ticks above 1 ms are almost all in double-support weight shifts. **Hierarchical misses the 2 ms period at P99 in stepping.** Per the owner's instruction, weighted is the operational baseline and hierarchical is preserved.

**Push recovery** (standing, 0.2 s pelvis push at t = 1 s; `scripts/wbc_push_matrix.sh`). Capture-point limits without stepping: about 17 N s lateral and 10 N s forward.

| push | hierarchical | weighted |
|---|---|---|
| lateral 8 N s | recovers: peak CoM deviation 9 mm, pelvis 0.035 rad | recovers: 9 mm, 0.036 rad |
| lateral 14 N s | recovers: 16 mm, 0.072 rad (arms at limit) | recovers: 21 mm, 0.065 rad (2 WBC failures, reused torque) |
| lateral 20 N s | recovers: 22 mm, **0.82 rad** pelvis (hip strategy) | recovers: 61 mm, 0.092 rad (58 failures, reused torque, 0 fallback ticks) |
| forward 6 N s | recovers: 6.5 mm | recovers: 6.7 mm |
| forward 10 N s | recovers: 11 mm, 0.40 rad | recovers: 20 mm, 0.046 rad |
| backward 10 N s | recovers: 11 mm | recovers: 42 mm |
| forward 14 N s | **falls** | recovers: 66 mm, 0.064 rad |

**Interpretation (measured, one plant, ground truth).**
- *Hierarchy:* enforces the level-1 CoM to the limit of the hardware. It holds the CoM tight by upper-body motion and fails once that saturates.
- *Weighted:* lets the CoM deviate and recovers larger forward pushes with small pelvis motion.
- Neither mode steps to recover. That needs the MPC and a stepping strategy (M7–M9).

**Videos (local, not committed):** `bench_results/videos/g1_wbc_{stand,squat,shift_x,shift_y,arms,single_leg,step,push_weighted}.mp4`, rendered with `tools/replay.py`.

## M4 final (corrected) — DOF-budgeted hierarchy, measured non-foot contacts, counted touchdowns (2026-12-13)
> **Superseded by "M4 final, revision 2" below**, which adds abducted arms and ROBUST level QPs. This table stays as the record of the BALANCE-mode results.
**Setup**
- Scripts: `scripts/wbc_demo_matrix.sh` and `scripts/wbc_push_matrix.sh`.
- Log: `benchmark_logs/m4_wbc_final.txt`.
- **Pass criteria:** no fall, the expected touchdowns, and **zero non-foot plant contacts** (self-collision, or knee/hand/torso on the floor; counted from every MuJoCo contact that is not foot on floor).
- Ground-truth state; contact_kp 100 with settled anchors.
- **Hierarchical (`wbc.conf`), levels:**
  - 2: CoM, pelvis orientation, swing foot, arm posture (22 rows within the 23 single-support DOF);
  - 3: angular-momentum damping;
  - 4: posture and torque.
- **Weighted (`wbc_weighted.conf`):** swing-foot weight 2000; with 100 the swing foot could not reach the ground against the CoM task.

| demo | hierarchical: failures (reused ticks), touchdowns, non-foot, CoM err, pelvis err, τ/τ_max, latency P50 / P99 / max | weighted: same |
|---|---|---|
| stand 5 s | 0, –, 0, 0.8 mm, 0.001, 0.08, 159 / 218 / 861 µs | 0, –, 0, 0.6 mm, 0.001, 0.08, 123 / 168 / 568 µs |
| squat 8 cm | 0, –, 0, 0.8 mm, 0.001, 0.15, 154 / 198 / 667 µs | 0, –, 0, 8.0 mm, 0.002, 0.14, 122 / 155 / 587 µs |
| forward shift | 0, –, 0, 1.8 mm, 0.001, 0.50, 153 / 201 / 702 µs | 0, –, 0, 2.0 mm, 0.001, 0.18, 124 / 162 / 462 µs |
| lateral shift | 0, –, 0, 4.2 mm, 0.004, 0.20, 179 / 223 / 406 µs | 0, –, 0, 4.4 mm, 0.004, 0.18, 143 / 187 / 371 µs |
| arm motion | 0, –, 0, 0.8 mm, 0.001, 0.14, 163 / 205 / 1109 µs | 0, –, 0, 1.1 mm, 0.001, 0.13, 124 / 157 / 498 µs |
| single-leg balance | 3, 1, 0, 10.4 mm, 0.015, 1.00, 151 / 233 / 1735 µs | 0, 1, 0, 7.5 mm, 0.010, 0.35, 124 / 182 / 405 µs |
| step in place 30 s | 34, 8, 0, 31.4 mm, 0.118, 1.00, 185 / 318 / 2090 µs | **0, 8, 0, 7.8 mm, 0.010, 0.35, 142 / 190 / 652 µs** |

All hierarchical failures are first-level QP failures in weight-shift phases. They are covered by the bounded torque reuse, with 0 PD-fallback ticks; their cause is open.

**Push recovery** (standing, 0.2 s pelvis push)

| push | hierarchical | weighted |
|---|---|---|
| lateral 8 N s | recovers (peak 9 mm) | recovers (9 mm) |
| lateral 14 N s | recovers (21 mm) | recovers (22 mm; 9 reused ticks) |
| lateral 20 N s | recovers (61 mm; 13 reused) | recovers (62 mm; 49 reused) |
| forward 6 / 10 N s | recovers (7 / 19 mm) | recovers (7 / 20 mm) |
| backward 10 N s | **falls** | recovers (42 mm) |
| forward 14 N s | **falls** | recovers (66 mm; 1 reused) |

The lateral pushes still show 12–62 ticks of non-foot contact in both modes. These are not yet attributed; arm motion is suspected.

**Conclusions (measured, ground truth, one plant).**
- **Weighted is the operational baseline.** It passes everything, with 0 failures in every demo, P99 ≤ 190 µs and no saturation.
- **Hierarchical works** once its levels are DOF-budgeted. Its residual failures and push weaknesses are open.
- **DOF budgeting is essential for strict hierarchies.** A high level with many rows silently starved a lower but essential task: the swing leg folded up to the hip. A lone CoM at level 1 used the arms as reaction masses, which struck the body.

**Delay sensitivity (weighted, stand and step):** 2 ms and 4 ms command delay give the same results as 0 ms (0 failures, CoM error unchanged).

**Regression:** `tests/humanoid_controllers/test_wbc_closed_loop.cpp` covers weighted stand plus one step (with a touchdown count) and hierarchical stand, including the non-foot contact check.

## M4 final, revision 2 — abducted arms, ROBUST level QPs, classified failures (2026-12-13; D-031)
**Setup.** As in "M4 final (corrected)", with two changes: shoulder roll 0.2 rad (mirrored) in the standing posture, and HPIPM ROBUST mode for the level QPs. Log: `benchmark_logs/m4_wbc_final_r2.txt`, which also contains the BALANCE-mode runs with the new arm posture. Ground-truth state.

| demo | hierarchical: failures, touchdowns, non-foot, CoM err, pelvis err, τ/τ_max, latency P50 / P99 / max | weighted: same |
|---|---|---|
| stand 5 s | 0, –, 0, 0.8 mm, 0.001, 0.07, 172 / 219 / 356 µs | 0, –, 0, 0.6 mm, 0.001, 0.08, 152 / 197 / 500 µs |
| squat 8 cm | 0, –, 0, 0.8 mm, 0.001, 0.15, 180 / 235 / 745 µs | 0, –, 0, 8.0 mm, 0.002, 0.14, 149 / 193 / 615 µs |
| forward shift | 0, –, 0, 1.8 mm, 0.001, 0.50, 185 / 255 / 767 µs | 0, –, 0, 2.0 mm, 0.001, 0.18, 154 / 186 / 397 µs |
| lateral shift | 0, –, 0, 4.2 mm, 0.004, 0.20, 257 / 359 / 557 µs | 0, –, 0, 4.4 mm, 0.004, 0.18, 213 / 289 / 633 µs |
| arm motion | 0, –, 0, 0.8 mm, 0.001, 0.13, 186 / 241 / 756 µs | 0, –, 0, 1.3 mm, 0.001, 0.13, 157 / 208 / 619 µs |
| single-leg balance | 0, 1, 0, 1.0 mm, 0.010, 1.00, 185 / 326 / 731 µs | 0, 1, 0, 7.5 mm, 0.010, 0.35, 155 / 258 / 576 µs |
| step in place 30 s | 0, 8, 0, **32.5 mm, 0.223 rad**, 1.00, 270 / 413 / 756 µs | **0, 8, 0, 7.8 mm, 0.010, 0.35, 206 / 284 / 586 µs** |

**Push recovery** (standing, 0.2 s pelvis push; peak CoM deviation; non-foot contacts 0 unless stated)

| push | hierarchical | weighted |
|---|---|---|
| lateral 8 / 14 / 20 N s | recovers (9 / 21 / 60 mm) | recovers (9 / 22 / 62 mm) |
| forward 6 / 10 N s | recovers (7 / 19 mm) | recovers (7 / 20 mm) |
| backward 10 N s | **falls**, with 0 solver failures | recovers (42 mm) |
| forward 14 N s | recovers (61 mm; 5 reused ticks) | recovers (66 mm) |

**Conclusions (measured, ground truth, one plant)**
- **The weighted mode passes everything:** 0 solver failures, no non-foot contacts, P99 ≤ 289 µs, every tested push recovered.
- **Every earlier reused-torque tick in the weighted pushes was a numerical BALANCE stall.**
- **Hierarchical stepping and the backward push remain open** (D-031).

## M7 — centroidal MPC + weighted WBC in MuJoCo, lockstep, ground truth (2026-12-13; D-032)
**Setup**
- `apps/g1_mpc_sim`, run with `wbc_weighted.conf` and `mpc.conf`: N = 25, dt = 0.02 s, O1 full-step RTI-1, μ = 0.6.
- The WBC alone stands until 1.0 s; the anchors settle at 0.5 s.
- The MPC latency is a lockstep wall time. It is not fed back to simulated time and was measured on the unpinned laptop.
- Log: `benchmark_logs/m7_mpc_wbc_lockstep.txt`.

| run | MPC published | MPC per tick median / P99 | WBC failures | max CoM error | result |
|---|---|---|---|---|---|
| shadow, 6 s | 250 / 250 | 7.4 / 8.6 ms | 0 | 0.5 mm | stands. Σf_z within 1.5 % of m·g; MPC vs WBC left f_z within 2.3 N |
| stand, policy delay 20 ms, 15 s | 700 / 700 | 6.9 / 8.1 ms | 0 | 0.5 mm | stands |
| stand, delay 6 / 10 / 14 ms | 700 / 700 each | 7.1–7.5 / 8.4–8.7 ms | 0 | 0.5 mm | stands |
| stand, delay 0 / 2 ms | 303 / 355 and 392 / 440 | — | yes | — | **falls** at 8.1 / 9.8 s: a slowly growing oscillation (open) |
| step in place, N = 25, `com_sway` 0 | 76 / 141 | — | 174 | — | **falls** after the first step. Reference infeasible: CoM held at the midpoint in single support (D-032) |
| step in place, N = 50 | 445 / 550 | 21.6 / 132 ms | 48 | 0.21 m | 9 steps in 12 s, poor: arm–torso contacts |

**Cold start:** 21–27 ms (50 SQP iterations).


**After the handling fixes** (D-032 follow-up; log `benchmark_logs/m7_mpc_step_quasistatic.txt`)

| run | MPC published | MPC per tick median / P99 | WBC failures | touchdowns | non-foot | max CoM error | pelvis err | τ/τ_max |
|---|---|---|---|---|---|---|---|---|
| quasi-static step in place, 30 s | 1449 / 1450 | 8.3 / 10.6 ms | 0 | 8 | 0 | 1.5 mm | 0.020 rad | 0.47 |
| stand, 15 s | 700 / 700 | 6.5 / 8.5 ms | 0 | – | 0 | 0.5 mm | 0.000 rad | 0.08 |

## M9 — MPC + WBC stepping and walking in MuJoCo (2026-12-13; D-033)
**Setup**
- `scripts/mpc_walk_matrix.sh`; log `benchmark_logs/m9_mpc_walking.txt`.
- Ground-truth state, lockstep, policy delay 20 ms.
- MPC: N = 25, dt = 0.02 s, O1 full-step RTI-1. WBC: weighted.
- LIP reference; 0.5 s swing, 0.6 s double support, 5 cm step height, `max_step` 0.15 m.
- Laptop Release, unpinned. MPC times are lockstep wall times, not fed back to simulated time.

| run (20 s unless noted) | plans published | MPC median / P99 | result |
|---|---|---|---|
| stand, 15 s | 700 / 700 | 6.1 / 7.8 ms | stands |
| quasi-static step in place, 30 s (sway reference) | 1450 / 1450 | 7.8 / 10.0 ms | 8 steps |
| dynamic step in place | 950 / 950 | 6.9 / 8.8 ms | 17 steps |
| walk forward 0.1 m/s | 950 / 950 | 8.7 / 11.3 ms | 1.78 m |
| walk forward, 0.2 m/s commanded | 950 / 950 | 8.2 / 10.7 ms | 2.42 m (stride limit 0.136 m/s) |
| walk backward −0.05 m/s | 950 / 950 | 8.2 / 10.4 ms | −0.89 m |
| walk lateral 0.05 m/s | 950 / 950 | 8.2 / 10.6 ms | +0.84 m in y |
| turn 0.2 rad/s | 948 / 950 | 8.0 / 10.3 ms | first run: yaw 2.80 rad (≈ 3.6 commanded). **Fixed (D-033 follow-up): 3.656 rad** |
| forward 0.1 + turn 0.15 rad/s | 948 / 950 | 7.5 / 9.9 ms | first run: arc, yaw 2.10 rad. **Fixed: (0.30, 1.30) m, yaw 2.74 rad (≈ 2.75)** |
| walk 0.1 m/s, stop at 10 s, 16 s | 750 / 750 | 7.3 / 10.1 ms | 0.82 m, at rest (speed 0.000 m/s) |

**In every run:** 0 WBC failures, 0 stale ticks, 0 non-foot contacts. Max CoM error 2.0–2.5 mm, max pelvis error ≤ 0.025 rad, max τ/τ_max ≤ 0.68.

## M5 — estimated state (contact-aided KF) and the safety supervisor (2026-12-13; D-034, D-035)
**Setup**
- **No ground truth in the control loop.** It is used only for initialization (base position and velocity) and for evaluation.
- **Logs:**
  - `benchmark_logs/m5_wbc_demos_kf.txt` (all WBC demos, both modes, on the estimate);
  - `benchmark_logs/m5_mpc_walking_kf.txt` (MPC matrix on the estimate, without and with sensor noise).
- **Noise run:**
  - gyro 5e-4 rad/s and accelerometer 1e-2 m/s²: MJCF sensor metadata;
  - encoders 1e-4 rad and 1e-2 rad/s, orientation 1e-3 rad: test values.

**Estimator accuracy over the MPC matrix**

| sensor noise | base drift xy / z | world-velocity error RMS | max after 1 s | orientation max |
|---|---|---|---|---|
| none | ≤ 5.4 mm / 2.1 mm | 6–11 mm/s | ≤ 0.107 m/s | ≤ 1.0 mrad |
| as above | ≤ 6.1 mm / 2.2 mm | 8–12 mm/s | ≤ 0.113 m/s | ≤ 5.3 mrad |

The 0.26 m/s maximum velocity error occurs at t = 0.010 s, during the initial 1 mm drop onto the floor.

**Caveat on these numbers:** the simulated IMU orientation is the true orientation plus white noise, with no bias or yaw drift. The drift values are therefore lower bounds for hardware.

**Control on the estimate**
- **MPC + WBC:** every run of the M9 matrix, with and without noise, gives the same steps, distances and headings as on ground truth (e.g. walk 0.1 m/s: 1.778 m / 20 s). 0 WBC failures, 0 non-foot contacts.
- **WBC demos, all 7, both modes:** 0 failures. Weighted CoM errors are within 1 mm of the ground-truth runs.
  - Hierarchical stand has a τ transient in the first 24 ms (initial drop).
  - Hierarchical stepping drifts 3.4 cm in xy, with its known pelvis excursion (0.30 rad).

**Safety supervisor in the loop**
- Identical results everywhere, staying nominal.
- Exception: hierarchical stepping, 1846 degraded ticks (a joint slightly past its URDF limit, within the margin).
- Fault injection (NaN sensor at 5.000 s during walking): damping at 5.000 s.

## M7 — push comparison, MPC + WBC vs WBC-only (2026-12-13; D-037)
**The M7 push criterion (≥ 1.5× WBC-only) is not met.** Both survive lateral pushes up to 20 N·s and forward up to 10 N·s; MPC + WBC has 3–4 mm larger peaks. Only WBC-only survives backward 10 N·s. Diagnosis and candidates: D-037. Log: `benchmark_logs/m7_push_comparison.txt`.

## M8 — realtime scheduler (2026-12-13; D-038)
`g1_mpc_sim --realtime`: MPC worker thread, triple buffers, activation at t0 + 20 ms, 500 Hz pacing on the wall clock. Laptop, stock kernel, no privileged changes. Log: `benchmark_logs/m8_realtime.txt`.

| run, 30 s | result | tick work median / P99 / max | overruns | policy arrival age median / P99 / max | deadline misses |
|---|---|---|---|---|---|
| stand | stands | 413 µs / 1.07 ms / 1.96 ms | 2 | 10 / 12 / 34 ms | 2 |
| walk 0.1 m/s | 2.79 m | 485 µs / 1.18 ms / 2.41 ms | 3 | 12 / 16 / 34 ms | 2 |
| walk 0.1 m/s + turn 0.15 rad/s | arc, yaw 4.2 rad | 478 µs / 1.34 ms / 2.11 ms | 2 | 12 / 16 / 30 ms | 1 |
| walk 0.1 m/s on the KF estimate | 2.79 m | 491 µs / 1.45 ms / 2.28 ms | 18 | 12 / 16 / 36 ms | 2 |

ThreadSanitizer (`tsan` preset): triple-buffer stress and the realtime closed loop are race-free, with MuJoCo internals suppressed.

## M11 (subset) — robustness smoke test (2026-12-13) — superseded by the multi-seed experiments (finding 9, D-046)
`scripts/robustness_sweep.sh`; log `benchmark_logs/m11_robustness_subset.txt`. MPC + WBC, lockstep, policy delay 20 ms, supervisor in the loop. Controllers assume μ = 0.6. **One seed per cell: a smoke test, not a success rate** (PLAN M11 asks for ≥ 50 seeds per axis; not done).

| perturbation | walk 0.1 m/s, ground truth | step in place, ground truth | walk 0.1 m/s, KF + sensor noise |
|---|---|---|---|
| plant friction 0.4 | 17 steps, 1.778 m | 17 steps | 17 steps, 1.774 m |
| plant friction 0.6 | 17 steps | 17 steps | 17 steps |
| plant friction 1.0 | 17 steps | 17 steps | 17 steps |
| command delay 2 ms | 17 steps | — | 17 steps |
| command delay 4 ms | 17 steps | — | 17 steps |

**In every cell:** 950/950 plans published, 0 WBC failures, 0 non-foot contacts, CoM error ≤ 2.9 mm, supervisor nominal throughout.

**Not covered:**
- mass and CoM errors;
- τ_max −20 %;
- solver-failure injection;
- multiple seeds;
- larger speeds.

## Final state of the MPC + WBC results (2026-12-13; current configuration)
**Setup.**
- **Configuration:** `mpc.sigma_hang` 0.005 (D-037 revision), swing yaw-rate feed-forward (D-033), supervisor in the loop.
- **Logs regenerated with the code of the review's last commit (D-046):** `m9_mpc_walking.txt`, `m5_mpc_walking_kf.txt` (noise via `--set`, reproducible), `m7_push_comparison.txt`, `m8_realtime.txt`, `m11_robustness_subset.txt`. The tables below give those numbers.
- **Changes from the 94a2b95 numbers.** Every end state and push outcome is the same. Plans are now gated on dynamics defects and stance rows (D-041), so 0–9 plans per run are rejected and never applied.
- **Superseded:** the tables in the M7, M9, M5, M8 and M11 sections above were measured with σ_hang 0.05 and, for turning, before the feed-forward. Where they differ, the numbers below govern.
- **Platform:** laptop, Release, unpinned; lockstep, policy delay 20 ms unless "realtime".

**Ground truth** (M9 matrix, 20 s unless noted)

| run | plans published | MPC median / P99 | outcome |
|---|---|---|---|
| stand, 15 s | 700 / 700 | 6.0 / 7.3 ms | stands |
| quasi-static step in place, 30 s | 1442 / 1450 (8 `stance_residual_plan`, D-043) | 7.6 / 10.1 ms | 8 steps |
| dynamic step in place | 950 / 950 | 7.8 / 10.1 ms | 17 steps |
| walk 0.1 m/s | 949 / 950 | 7.6 / 9.6 ms | 1.781 m |
| walk, 0.2 m/s commanded | 941 / 950 | 8.0 / 10.2 ms | 2.429 m (stride-limited) |
| walk −0.05 m/s | 950 / 950 | 7.5 / 9.7 ms | −0.884 m |
| walk lateral 0.05 m/s | 950 / 950 | 7.4 / 9.6 ms | +0.848 m |
| turn 0.2 rad/s | 950 / 950 | 7.8 / 10.8 ms | yaw −2.644 rad (≡ 3.64 rad unwrapped) |
| arc 0.1 m/s + 0.15 rad/s | 942 / 950 | 7.5 / 9.8 ms | to (0.29, 1.30) m |
| walk 0.1 m/s, stop at 10 s, 16 s | 749 / 750 | 7.0 / 9.7 ms | 0.822 m, at rest |

**In every run:**
- 0 WBC failures, 0 non-foot contacts, supervisor nominal;
- max CoM error 0.5–2.9 mm, max pelvis error ≤ 0.033 rad.

**On the KF estimate:** the same matrix gives the same outcomes. Drift is ≤ 4.3 mm (xy) and 2.0 mm (z); world-velocity RMS 5–10 mm/s; orientation ≤ 1 mrad.

**With sensor noise:** drift ≤ 7.4 mm and 2.1 mm; maximum velocity error after 1 s ≤ 0.042 m/s; orientation ≤ 5.3 mrad. The simulated IMU orientation is truth plus white noise. With constant biases, see D-046.

**Push comparison** (`m7_push_comparison.txt`)
- **MPC + WBC and WBC-only survive the same pushes:** lateral 8 / 14 / 20 N·s, forward 10 N·s, backward 10 N·s.
- **Both fall at:** lateral 30 / 40 N·s, forward 20 / 30 N·s, backward 20 / 30 N·s.
- **MPC peaks are 2.6–8.9 mm larger.**
- **The M7 criterion (≥ 1.5×) is not met.**

**Realtime** (`m8_realtime.txt`, 30 s each; stand, walk, arc, walk on the KF): all succeed.
- **Tick work:** P99 0.91–1.26 ms, max 2.0 ms.
- **Overruns:** 0–1 of 15 000 ticks.
- **Policy arrival age:** P99 12–16 ms, max 50 ms.
- **Deadline misses:** 1–2 per run; 0–1 inputs dropped.
- **Plans rejected by the gate:** 0–12 per run.

**Robustness subset** (`m11_robustness_subset.txt`; one seed per cell; superseded by D-046): every cell 949–950 of 950 published, 17 steps, 0 failures, CoM error ≤ 3.2 mm.
- friction 0.4 / 0.6 / 1.0;
- command delay 2 / 4 ms;
- KF with noise.

## Review of 94a2b95: findings and fixes (2026-12-13; laptop, MuJoCo, lockstep unless stated)
**Baseline for every comparison:** `94a2b95` binaries, rerun before any change.
- `bench_results/baseline_94a2b95/` (not committed);
- the walk matrix with a CSV per run;
- the WBC demo matrix.

Lockstep runs are deterministic, so a change that is meant to be outcome-neutral must reproduce these logs exactly, latency excluded.

### Findings 1 and 7: WBC regularization bias and output certification (D-039)
- **Bias** (`benchmark_logs/r1_wbc_regularization_bias.txt`):

  | Mode | Demos | Bias |
  |---|---|---|
  | Weighted | all | none: 0 coupled ticks (no free directions) |
  | Hierarchical | stand, arms, squat | ≤ 3e-9 |
  | Hierarchical | shift_y | CoM 1.4e-4 m/s² |
  | Hierarchical | single-leg | CoM 2.3e-3 m/s², pelvis 3.1e-3 rad/s², unload 5.7e-3 N |
  | Hierarchical | stepping | CoM 6.5e-3 m/s², pelvis 1.2e-2 rad/s², unload 0.40 N |

  These are one-shot biases, measured as the shift when the refinement runs to convergence.
- **Refinement cost** (sequential runs, hierarchical; WBC latency median / P99, cap 2 vs off):

  | Demo | Off (µs) | Cap 2 (µs) |
  |---|---|---|
  | single-leg | 183 / 337 | 215 / 594 |
  | stepping | 256 / 401 | 404 / 749 |

  Default off (D-039). Refined to convergence, the hierarchical stepping demo fell at 27.2 s, deterministically.
- **Certification:** a backend reporting success with NaN was certified `ok` before the fix (reproduced) and is refused now.
- **Regression:**
  - WBC demo matrix (both modes, 14 runs): identical to the baseline, latency excluded.
  - Walk matrix (11 runs): identical to the baseline. No viability conflict occurs in any of them, so the braking rule is exercised only by its unit test.

### Findings 3 and 6: validation order and estimator robustness (D-040)
- **Reproduction on 94a2b95:** `g1_mpc_sim --gait walk --vx 0.1 --estimator kf --inject-nan 3.0`.
  - The KF state became NaN (velocity RMS `nan`).
  - The MPC ran on it (32 rejected solves) and the WBC ran on it (316 failures).
  - Damping was latched only afterwards.
- **Fixed:** the tick order (`ControlLoop`). The tests show a NaN observation reaches neither the estimator nor the controller, and an observation gap invalidates the estimate before any controller runs.
- **Estimator tests:**
  - With a +0.3 rad knee encoder fault on a stance foot for 50 ms, the base position error is 0.7 mm with the χ² gate (25 ticks gated) and 5.7 mm without it.
  - Every-other observation (4 ms intervals taken from the time stamps): estimate within 3 mm.
- **Regression** (`bench_results/after_f36`, the commit's code):
  - **WBC demo matrix, ground truth (14 runs):** identical to the baseline.
  - **Walk matrix, ground truth (runs 1–10):** identical to the baseline.
  - **Walk on the KF (run 11 of the walk matrix):** same outcome; 1.782 m vs 1.783 m, CoM error 2.0 vs 2.2 mm. It is expected to differ, because contact confidence and gating changed the estimator.
  - **Walk matrix on the KF (10 runs):** all stand, 0 WBC failures, drift ≤ 4.4 mm (as `m5_mpc_walking_kf.txt`).
  - **WBC demo matrix on the KF (14 runs):** 0 failures, no fall, drift ≤ 3.5 mm. Weighted runs are unchanged. The hierarchical runs moved slightly: single-leg CoM error 6.3 mm (was 1.3 mm), stepping pelvis error 0.34 rad (was 0.30 rad). That demo is the marginal one (D-039).

### Finding 2: MPC publication gate, rejection handling, recovery (D-041)
Full data: `benchmark_logs/r2_mpc_gate.txt`.

**Nominal distributions** (11 runs, 10,489 plans; P99 / max):

| group | P99 | max |
|---|---|---|
| h̄_lin, joints | round-off | round-off |
| h̄_ang | 3.6e-4 m²/s | 1.2e-3 m²/s |
| base position | 8.1e-5 m | 7.9e-4 m |
| base orientation | 2.8e-4 rad | 1.6e-3 rad |
| initial state | 2e-15 | 6e-15 |
| stage-0 stance row | 2.7e-3 m/s | 1.4e-2 m/s |
| plan stance rows | 3.3e-3 m/s | 3.6e-2 m/s |
| gate time | 350 µs | 782 µs |

- Gate median 260 µs.
- Worst stages: 23–24, then 0.
- Defects are RTI residuals: the maximum h̄_ang defect is 1.2e-3 / 5e-6 / 4e-7 m²/s at 1 / 2 / 3 iterations.

**Thresholds** (physical, D-041):
- sampled stages: 0.01 m/s, 1e-3 m²/s, 5e-4 m, 1e-3 rad, 1e-3 rad;
- later stages: 10×.

**Validation** (28 runs not used for the thresholds; pushes, contact transitions, model mismatch, outages): no falls; walking, push and mismatch runs have 0–11 isolated rejections and 0 stale ticks.
- The first pass, which re-seeded after every rejection, cascaded into stopped walks. Fixed at the source by warm continuation.

**Final nominal matrix:** 28 of 10,489 plans rejected, 0 stale ticks, outcomes unchanged.

**Recovery:**
- before: outages of 0.3 s or more while walking → fall;
- after: 80 ms → walking continues; 0.3 s → stand; persistent at five gait phases → stand, then joint hold.

**Overhead** (realtime, concurrent WBC): gate 258–264 µs median, about 2.6 % of the MPC tick; 120–129 µs without the defect evaluation. No measurable effect on WBC latency or policy arrival.

**Regression:** WBC demo matrix (ground truth) identical to the 94a2b95 baseline. ctest 163/163.
- **Follow-ups:**
  - Push comparison: survivable pushes identical to the baseline, with 0 rejected plans.
  - KF walk matrix: all stand.
  - Realtime fault path: same outcomes as lockstep.
  - tsan: pass.
  - Recovery heading verified from a 0.6 rad yawed start; the recovery-timeout path tested.
  - One rejection per step in quasi-static stepping, at the first plan after each touchdown: to be diagnosed under finding 4.

### Finding 5: asynchronous warm starting (D-042)
- **Warm start shifted by the elapsed time** (deterministic test, stepping plan): a 3- or 4-period gap shifts by 3 or 4 stages.
  - Defects are lower than with the old one-stage shift: h̄_ang 1.8e-4 vs 2.5e-4 m²/s, orientation 5.7e-5 vs 1.5e-4 rad at a 4-period gap.
- **Worker stalls while walking** (realtime):

  | stall | warm-start shift | stale ticks | outcome |
  |---|---|---|---|
  | 40 ms | 2 stages | 0 | walking continues |
  | 150 ms | 8 stages | yes | bounded recovery, standing |

- **Dropped-input accounting is exact:** a 30 s realtime walk had 1449 outputs + 1 dropped = 1450 requests (before: double-counted).
- **Lockstep walk:** identical to the D-041 results.

### Finding 4: contact-mode mismatch (D-043)
Full data: `benchmark_logs/r4_contact_mismatch.txt`.
- **180 N foot lift while standing:** the pre-review controller falls; with adaptation the loss is detected, the foot re-contacted, and the supervisor stays nominal.
- **Premature touchdown in the air:** caught as a lost contact, re-contacted, the walk continues.
- **Late touchdowns of 100, 250 and 400 ms:** same outcomes as before (walk on; stand; stand).
- **Lifts of 220–250 N:** fall in both versions, through the supervisor's joint-limit reaction. Without the supervisor they are survived.
- **Nominal matrix:** 11 runs stand, mismatch ≤ 22 ms, end states within 0.3 mm.

### Finding 10: DCM recovery stepping (D-044)
Bisected survived impulse while standing, N·s; full data in `benchmark_logs/r10_recovery_step.txt`:

| push | WBC only | MPC, no step | MPC + recovery step |
|---|---|---|---|
| backward | 10.3 | 10.0 | 11.9 |
| forward | 14.1 | 13.1 | 13.1 |
| lateral | 23.1 | 22.7 | 22.5 |

- **M7 ≥ 1.5×: not met.**
- **Why:** lateral pushes load the push-side foot (a crossover step is not implemented); forward pushes trigger only when the CoM is already at the toes; the MPC rarely yields a valid plan for the imposed schedule change.

### Finding 8: allocation-free operational path (D-045)
- **Complete operational tick on the RT thread:** 0 allocations over 2599 walking ticks. The run includes contact transitions, handoffs, a contact loss and re-contact, injected QP failures, and invalid observations leading to Damping.
- **Contact-change ticks:** 0 allocations, lockstep and realtime (was 129–262 per run).
- **Walk matrix:** identical end states.
- **WBC demos:** 13 of 14 identical (hierarchical stepping slightly different, still passing).
- **WBC latency:** +2–6 % median in the demos.

### Finding 9: multi-seed robustness (D-046)
`scripts/robustness_seeds.py`; log `benchmark_logs/r9_robustness.txt`. Walk at 0.1 m/s, MPC + weighted WBC, lockstep, supervisor on. Outcome: walk / stop (no fall, gait stopped) / fall; Wilson 95 % intervals.

| axis (per-seed draw) | 12 s, 50 seeds: walk / stop / fall | 30 s |
|---|---|---|
| mass ×U(0.9, 1.1), links ±10 % | 50 / 0 / 0 | 10 seeds: 10 / 0 / 0 |
| torso CoM ±2 cm | 50 / 0 / 0 | 10 / 0 / 0 |
| plant μ U(0.4, 1.0) | 50 / 0 / 0 | 10 / 0 / 0 |
| torque limits ×U(0.8, 1.0) | 50 / 0 / 0 | 10 / 0 / 0 |
| delays: command U(2, 10) ms, observation U(0, 4) ms | 50 / 0 / 0 | 10 / 0 / 0 |
| touchdown detection U(0, 60) ms late, μ U(0.5, 1.0) | 50 / 0 / 0 | 10 / 0 / 0 |
| 1 % injected MPC and WBC solver failures | 50 / 0 / 0 | 10 / 0 / 0 |
| KF, 2× sensor noise | 49 / 1 / 0 | 50 seeds: 49 / 1 / 0 |
| KF, 2× noise + constant biases | 42 / 4 / 4 (walk CI 71.5–91.7 %) | 50 seeds: **37 / 3 / 10** (walk CI 60.4–84.1 %) |
| KF, combined at moderate levels | 50 / 0 / 0 | 50 seeds: 50 / 0 / 0 |

- **Max pelvis tilt at 30 s** (ground truth, runs without a fall):

  | case | tilt |
  |---|---|
  | nominal | 0.079 rad |
  | ground-truth axes | ≤ 0.100 rad |
  | noise | ≤ 0.163 rad |
  | combined | ≤ 0.140 rad |
  | sensor-bias | median 0.136 rad, max 0.407 rad |

- **Late-touchdown fix** (5 mm criterion during a held swing): sensor-axis falls at 12 s went from 6 to 4. Every other axis is unchanged.
- **Open failure:** with gyro and orientation biases together, the pelvis pitch diverges over seconds until the supervisor's 0.6 rad tilt limit latches Damping. Once the tilt has grown, the MPC plan extends it (one seed); the mechanism is not identified.
- **Torque axis non-binding** at this task (peak 0.48 of the URDF effort). The all-pass axes locate no failure boundary.
- **Determinism:** identical code, identical rows (100 of 100 compared).

## Owner decisions of 2026-12-13: IMU bias, estimator, observation faults (2026-12-14; laptop, Release, MuJoCo 3.17.0, lockstep)
Logs: `benchmark_logs/r11_imu_bias.txt` (D-047–D-049) and `benchmark_logs/r12_packet_faults.txt` (D-050). Walking at 0.1 m/s, supervisor on.

**Sensor axis** (2× noise; biases σ: encoders 2 mrad, gyro 5 mrad/s, accelerometer 0.05 m/s², IMU orientation 5 mrad).
| estimator | seeds | duration | walk / stop / fall | max tilt (no fall), median / max |
|---|---|---|---|---|
| KF | 1–50 | 30 s | 37 / 5 / 8 | 0.134 / 0.399 rad |
| EKF | 1–50 | 30 s | **50 / 0 / 0** | 0.094 / 0.105 |
| EKF | 101–200 (held out) | 60 s | **95 / 5 / 0** | 0.095 / 0.116 |
| KF, noise only | 1–50 | 30 s | 49 / 1 / 0 | 0.115 / 0.163 |
| EKF, noise only | 1–50 | 30 s | 50 / 0 / 0 | 0.092 / 0.107 |

**Standing** (D-049, standing re-anchor):
- a drifting position estimate at 3.8 mm/s (ground truth plus a ramp): fell at 11.3 s before, tilt 0.029 after;
- 300 s on the EKF with noise and biases: tilt 0.204 before, 0.056 after.

**Observation faults** (D-050; EKF; 22 walking onsets over one cycle + 5 standing per variant):
- **Bridged in 27 of 27:** 1, 4 or 10 % invalid packets, 4 missing, 6 ms late, 20 ms reordering. Gap ≤ 9 ms, tilt unchanged.
- **Escalated in 27 of 27:** gaps of 12 ms or more, 8 ms after the onset (joint hold in double support, Damping in single support); 33 % invalid packets after 304 ms.
- **No fall without an escalation.**

## Joint-limit recovery and adaptive RTI (2026-12-14; laptop, Release, MuJoCo 3.17.0, lockstep)
Logs: `benchmark_logs/r13_joint_limit_recovery.txt` (D-051) and `benchmark_logs/r14_adaptive_rti.txt` (D-052).

**Foot lifts** (right ankle, 0.15 s; falls).
| configuration | standing 150/180/220/250 N (3 onsets each) | walking 150/180/220/250 N (12 onsets each) |
|---|---|---|
| previous supervisor | 0/0/3/3 | 3/7/10/11 |
| D-051 recovery | 0/0/0/0 | 2/3/5/7 |
| no supervisor | 0/0/0/0 | 2/4/5/7 |
| D-051, plant without range limits | 0/0/0/0 | 2/3/5/7 (overshoot median 0.50 rad vs 0.10) |

**EKF sensor axis, MPC iterations** (walk / stop / fall; MPC time per tick).
| variant | 100 held-out seeds, 60 s | MPC time (5 seeds, unloaded) |
|---|---|---|
| RTI-1 | 95 / 5 / 0 | median 8.5, P99 ≈ 12, max 14 ms |
| RTI-2 | 100 / 0 / 0 | median 18, P99 22–23, max 27 ms (deadline 20 ms) |
| adaptive (19 ms budget) | 95 / 5 / 0 | P99 median 13.0, max 24.3 ms (100 seeds) |

Independent seeds 201–300, 30 s: RTI-1 99 / 1 / 0; RTI-2 100 / 0 / 0 (MPC P99 median 25.2 ms with 6 runs in parallel); adaptive 99 / 1 / 0.

## RTI-2 / adaptive RTI at 50 Hz: CPU optimization (2026-12-14; D-053; laptop, Release, MuJoCo 3.17.0)
**Protocol** (D-053). Latency comes only from sequential runs: one process at a time, threads pinned to P-cores (pthread affinity of our own threads; no privileged change), arms interleaved per seed, per-core thermal-throttle counters, temperatures and frequencies recorded before and after each run (`scripts/mpc_latency_protocol.py`; summaries `scripts/mpc_latency_summary.py`). Times are on the monotonic clock. *Request → publication* runs from the control thread's request stamp (state and planner copied) to the worker's hand-over of the output; in lockstep it equals the MPC computation of `update()`, preparation included (the D-052 numbers excluded `measuredState`, the warm-start shift and the configuration). Cold starts are excluded. Arms: the instrumented `cc44464` binary (bitwise the computation of `c5ec2b6`; frozen in `bench_results/instr_cc44464`) and the optimized `17f9a0a` binary (`bench_results/opt2_17f9a0a`), both with the `c5ec2b6` configuration files. Seeds: the five held-out stops 133, 163, 184, 195, 196 (EKF sensor axis, walk 0.1 m/s, 60 s). Machine state of the comparison below: package 50–60 °C, control core median 4.45–4.99 GHz, throttle ≤ 25 ms per run on the measured cores.

**Where the time went** (baseline RTI-2, seed 133, solo; mean of requests within 10 % of the median, µs): HPIPM 6461 (2 QPs, 8.3 interior-point iterations each), derivative evaluation 3181 (3 passes), equality projection 2114, linearization 1010 (3), `referenceInput` 685 (a `pinocchio::Data` built on each of 25 calls), pack 360, value evaluation 316 (2 trial points), residuals 238, KKT check 239, re-creation 235, gate 230, recovery 167. The QP path was 62 % of the request.

**Changes** (each checked bitwise in closed loop: qpos logs of RTI-1, RTI-2 and adaptive identical to `c5ec2b6`, serial and on 3 and 4 threads):
1. full step without merit, penalty or trial-point evaluation; no linearization after the last iteration of a warm tick (the gate certifies); `referenceInput` and the gate's sole state in caller workspaces (MATHEMATICS §4, "Work that full-step RTI does not need");
2. a persistent worker pool for the stage-local phases (evaluation, linearization, projection, recovery, KKT check, gate evaluations), held for one request so that helpers do not wake from deep idle after the serial HPIPM solve.

**Isolated stage evaluation** (`bench_stage_parallel`, 26 stages, swing on stages 6–15, caller on CPU 3, helpers on 4, 5, 2; 2000 calls; µs, median / P99):
| participants | derivatives, all stages | values only | one warm iteration (QP included) |
|---|---|---|---|
| 1 | 820 / 997 | 94 / 122 | 6701 / 8108 |
| 2 | 454 / 541 (1.81×) | 49 / 62 | 5589 / 6282 (1.20×) |
| 3 | 319 / 389 (2.57×) | 37 / 42 | 5320 / 5927 (1.26×) |
| 4 | 256 / 291 (3.20×) | 29 / 34 | 5398 / 5910 (1.24×) |

**Closed loop, lockstep** (5 seeds × 60 s, ≈ 2950 requests per arm; request → publication, ms):
| arm | walk / stop / fall | rejected (bursts ≥ 3) | P50 | P95 | P99 | P99.9 | max | > 20 ms |
|---|---|---|---|---|---|---|---|---|
| baseline RTI-1 | 0 / 5 / 0 | 41 (5) | 6.89 | 8.25 | 9.08 | 10.16 | 11.60 | 0 |
| baseline RTI-2 | 5 / 0 / 0 | 0 | 14.18 | 16.39 | 17.54 | 19.49 | 21.83 | 5 (0.03 %) |
| optimized RTI-1, serial | 0 / 5 / 0 | 41 (5) | 4.76 | 6.08 | 7.00 | 8.13 | 9.54 | 0 |
| optimized RTI-2, serial | 5 / 0 / 0 | 0 | 11.90 | 14.10 | 15.12 | 16.55 | 18.62 | 0 |
| optimized RTI-2, 2 threads | 5 / 0 / 0 | 0 | 9.87 | 12.04 | 13.06 | 14.35 | 15.87 | 0 |
| optimized RTI-2, 3 threads | 5 / 0 / 0 | 0 | 9.43 | 11.64 | 12.58 | 13.81 | 15.11 | 0 |
| optimized RTI-2, 4 threads | 5 / 0 / 0 | 0 | 9.41 | 11.61 | 12.53 | 13.86 | 14.99 | 0 |
| optimized RTI-1, 3 threads | 0 / 5 / 0 | 41 (5) | 3.56 | 4.87 | 5.77 | 6.64 | 7.34 | 0 |
| optimized adaptive (≤ 2 extra), 3 threads | **5 / 0 / 0** | **0** | 4.90 | 6.10 | 8.41 | 11.33 | 12.12 | 0 |

- RTI-2 P99 17.54 → 12.58 ms (1.39×) on 3 threads; the serial changes alone give 1.16×. The remaining floor is HPIPM's sequential Riccati recursion (two QPs, about 6.2 ms at the median).
- A fourth thread adds nothing at P99: it lowers the control core's turbo frequency (4.45 against 4.66 GHz median) and the serial HPIPM solve slows by about as much as the parallel phases gain.
- The rejected plans and the outcomes are the same for serial and parallel arms of one variant (bitwise-equal computation); only the adaptive arm's decisions depend on time.
- Adaptive RTI with the end-to-end deadline walked all five seeds without a single rejected plan: an extra iteration at each early or late touchdown fits the deadline easily once a request costs 5 ms. It is still wall-clock dependent (MATHEMATICS §9).
- Earlier solo baseline run (`bench_results/lat_baseline`, hotter machine: package 80–98 °C, 4.50–4.88 GHz): RTI-2 P99 19.63, P99.9 21.87, max 24.50 ms, 0.74 % over 20 ms. Thermal state alone moves the baseline P99 by 2 ms.

**Closed loop, realtime** (`--realtime`: the WBC at 500 Hz on CPU 3 with the plant, the MPC worker on CPU 4, pool helpers on CPUs 5, 2, 1; wall-clock pacing with `clock_nanosleep`, stock kernel, no privileged settings; same 5 seeds × 60 s, interleaved; `bench_results/lat_final/realtime`, binary `opt3_rt` = `17f9a0a` plus the control-tick timer). *Request → publication* includes queueing on the worker; *arrival* is request → collection by the control thread (quantized to its 2 ms tick). Control tick = observation checks, estimator, controller, supervisor (no plant).
| arm | walk / stop / fall | request → publication P50 / P99 / P99.9 / max [ms] | > 20 ms | arrival P99 / max [ms] | arrivals > 20 ms | control tick P99 per run, max [µs] |
|---|---|---|---|---|---|---|
| baseline RTI-1 | 0 / 5 / 0 | 7.03 / 9.31 / 10.56 / 24.15 | 3 | 10.14 / 25.97 | 5 | (not timed in that binary) |
| baseline RTI-2 | 5 / 0 / 0 | 14.30 / 17.64 / 19.99 / 28.10 | 14 (0.09 %) | 18.25 / 29.98 | 59 (0.40 %) | (not timed) |
| optimized RTI-1, 3 threads | 0 / 5 / 0 | 3.79 / 6.02 / 7.13 / 11.69 | 0 | 6.37 / 12.06 | 0 | 568–637, 1029 |
| optimized RTI-2, serial | 5 / 0 / 0 | 11.99 / 15.18 / 17.40 / 25.63 | 5 | 16.10 / 26.09 | 7 | 590–614, 1991 |
| optimized RTI-2, 2 threads | 5 / 0 / 0 | 10.21 / 13.59 / 15.18 / 16.61 | 0 | 14.07 / 18.05 | 0 | 570–630, 1487 |
| **optimized RTI-2, 3 threads** | **5 / 0 / 0** | **9.79 / 13.20 / 14.72 / 15.47** | **0** | **14.08 / 16.46** | **0** | **647–687, 1330** |
| optimized RTI-2, 4 threads | 5 / 0 / 0 | 9.79 / 13.21 / 14.37 / 16.00 | 0 | 14.13 / 25.32 | 1 | 631–698, 2606 |
| optimized adaptive, 3 threads | 5 / 0 / 0 (0 rejected) | 5.21 / 8.95 / 11.95 / 13.41 | 0 | 9.93 / 14.12 | 0 | 584–658, 840 |

- Arrival classes: in every 3- and 4-thread arm and in RTI-1 the only late policy of a run was its cold start (≈ 25 ms), activated within the 10 ms lateness bound; all warm policies were on time. In the serial RTI-2 arm the five cold starts expired (discarded, never activated) and 5 warm policies were late (activated on receipt).
- Control tick: the owner's 1.5 ms target is met at P99 in every run (≤ 0.70 ms); single ticks above 1.5 ms occurred twice in 150 000 (serial and 4-thread RTI-2 arms), none with 3 threads.
- Targets (owner, D-053): RTI-2 request → publication P99 13.2 ms < 16 ms; deadline misses 0 of 14 745 warm requests (3 threads). Laptop only: the Jetson is unmeasured and will be slower.

## WBC torque continuity (2026-12-14; D-054; laptop, Release, MuJoCo, ground truth, `g1_sim --controller wbc`)
`scripts/wbc_continuity_matrix.py`, 4 jobs in parallel on E-cores while other sweeps ran: **the latency columns are not controlled** (the D-039 sequential numbers stand). Feed-forward torque rate per tick: largest joint, t > 0.5 s.
| demo | variant | fall | WBC failures | max CoM error [mm] | max \|τ\|/effort | rate RMS [N·m/s] | per tick P95 / P99 [N·m/s] |
|---|---|---|---|---|---|---|---|
| single-leg 14 s | weighted | – | 0 | 7.5 | 0.35 | 153 | 37 / 59 |
| | strict hierarchy | – | 0 | 1.0 | 1.00 | 378 | 229 / 2239 |
| | + centred regularization | – | 0 | 6.2 | 1.00 | 480 | 720 / 8098 |
| | + torque continuity (level 4, 1e-2) | – | 0 | 11.5 | 1.00 | 514 | 1227 / 8408 |
| | + wrench continuity (level 3, 1e-2) | – | 0 | 1.0 | 0.94 | 410 | 304 / 1795 |
| | refined (≤ 2) | – | 0 | 1.0 | 1.00 | 409 | 287 / 2508 |
| | refined (≤ 50) | – | 0 | 8.7 | 1.00 | 509 | 1075 / 8828 |
| stepping 30 s | weighted | – | 0 | 7.8 | 0.35 | 158 | 69 / 204 |
| | strict hierarchy | – | 0 | 34.3 | 1.00 | 790 | 2294 / 10370 |
| | + centred regularization | – | 2 | 32.2 | 1.00 | 800 | 2473 / 10888 |
| | + torque continuity (level 4, 1e-2) | – | 0 | 34.2 | 1.00 | 846 | 2622 / 11379 |
| | + wrench continuity (level 3, 1e-2) | – | 0 (3 degraded) | 10.5 | 0.96 | 1091 | 3862 / 14308 |
| | refined (≤ 2) | – | 3 | 33.1 | 1.00 | 893 | 2457 / 10982 |
| | refined (≤ 50) | – | 0 | 35.2 | 0.93 | 802 | 2548 / 11106 |
| | refined (≤ 50) + centred | – | 0 (1 degraded) | 19.3 | 0.98 | 873 | 2280 / 11804 |
- Squat and lateral shift: every variant within 1 N·m/s RMS of the others (no contact-force bound becomes active).
- The weighted rows were first computed with the (inactive) continuity tasks registered, whose zero rows change the weighted level's arithmetic (the shipped closed loop then differed from `c5ec2b6` in the last bits). The tasks are now registered only with a positive weight (HEAD bitwise identical to `c5ec2b6` again); the weighted rows re-run at HEAD are identical at the printed precision. The hierarchical rows were not affected (the tasks sat in their own, skipped, level).
- Further probes on stepping (strict hierarchy): wrench continuity at level 4 fell at every weight (1e-4, 1e-3, 1e-2; falls at 11.4–25.9 s); at level 2 it fell at 3.5 s; torque continuity at level 4 with 1e-3 fell at 15.6 s; ε = 1e-5 instead of 1e-7: P99 8357 N·m/s, no fall (it changes the regularization bias for every level, so it is not a continuity fix).
- Diagnosis (per-tick level residuals and free dimensions): see MATHEMATICS §11 "Torque continuity options".

## EKF observability along closed-loop trajectories (2026-12-14; D-055; laptop, MuJoCo, EKF, clean sensors, 20 s runs, 1 s windows)
`bench_results/ekf_obs/`. Directions with scaled information ≥ 1 (of 21), min–max over windows after the MPC start:
| run | default (flat-sole + heading rows) | no heading row | no flat-sole rows |
|---|---|---|---|
| stand | 19–19 (unobservable: horizontal translation) | 18–18 (+ yaw, 1e-8) | 18–18 (+ pitch/forward accel bias, 5e-5) |
| walk 0.1 m/s | 16–19 (+ the swing foot while it swings) | 15–18 (+ yaw, 4.8e-2) | 15–19 (+ pitch/forward accel bias, 2.8e-2) |

**Robustness, lockstep** (D-053 protocol: identical sensor realizations, plant parameters, commands and fault schedules per seed; frozen binaries `baseline_c5ec2b6` and `opt3_rt`, both checked bitwise against `c5ec2b6`; EKF; deterministic arms 12 jobs in parallel, so their MPC times are load-inflated and **not** latency evidence; `bench_results/robust_d053`). Walk / stop / fall; rejected plans (bursts ≥ 3); max CoM error.
| set | original RTI-1 (`c5ec2b6`) | optimized RTI-1 | optimized RTI-2 |
|---|---|---|---|
| 5 stopped seeds, 60 s (lockstep and realtime) | 0 / 5 / 0 | 0 / 5 / 0 | **5 / 0 / 0** |
| held-out 101–200, 60 s | 95 / 5 / 0; 1970 (42); 53 mm | identical, seed by seed | **100 / 0 / 0; 0 (0); 4 mm** |
| independent 201–300, 30 s | 99 / 1 / 0; 900 (8); 46 mm | identical, seed by seed | **100 / 0 / 0; 0 (0); 4 mm** |
| **untouched 301–400, 60 s** | 100 / 0 / 0; 2109 (48); 53 mm | identical, seed by seed | **100 / 0 / 0; 0 (0); 4 mm** |
| ten axes, 301–320, 12 s (200 runs) | 200 / 0 / 0; 537 | identical | 200 / 0 / 0; 311 |
- Optimized RTI-1 reproduces the original exactly (outcome, end position, rejections, bursts, tilt, WBC failures, supervisor mode) on every seed of every set, as the bitwise equivalence predicts.
- RTI-2 removes every stop and every rejection burst of the sensor-axis sets and reduces the worst CoM tracking error 13×. On the ten axes all arms walk; the remaining rejections there are the solver axis's injected failures.
- WBC failures, torque saturation (max |τ|/effort ≤ 0.74) and non-foot contacts (0) do not differ materially between arms.
- **Adaptive arm** (lockstep, 6 jobs at a time each pinned to one P-core, serial pool; its extra iterations depend on wall-clock time, and in lockstep every certified plan counts as on time, so this shows which iterations the deadline check refused under that load): held-out 95 / 5 / 0 (224 extra iterations taken, 2241 refused; the five stops are RTI-1's), independent 99 / 1 / 0, untouched 100 / 0 / 0 (269 taken, 2405 refused; 2049 rejected plans, 46 bursts), ten axes 200 / 0 / 0. Under this load it behaves like RTI-1; alone with 3 threads it walked the five stopped seeds without a rejected plan (realtime table above). Its outcome is machine-timing dependent.

**Realtime on untouched seeds 301–310** (60 s each, pinned as above, interleaved; binary `opt4_d1e19ca`, allocation-free MPC, lateness bound 10 ms; `bench_results/lat_final/realtime_untouched`):
| arm | walk / stop / fall | rejected (bursts) | request → publication P50 / P99 / P99.9 / max [ms] | > 20 ms | arrivals on time / late / expired |
|---|---|---|---|---|---|
| baseline RTI-1 (`c5ec2b6`) | 10 / 0 / 0 | 237 (5) | 8.44 / 10.71 / 11.93 / 26.17 | 7 | (not classified in that binary) |
| optimized RTI-2, 3 threads | 10 / 0 / 0 | **0** | 9.71 / **12.93** / 14.33 / 25.83 | 2 (0.01 %) | 29 488 / 2 / 0 |
| optimized adaptive, 3 threads | 10 / 0 / 0 | **0** | 5.20 / 8.02 / 11.87 / 17.93 | 0 | 29 489 / 0 / 0 |

~~**Unpinned realtime** (seeds 133, 184, 195): falls within 3 s~~ — **invalid**: those runs inherited the harness's single-CPU affinity (D-053 addendum). Corrected (`bench_results/lat_final/unpinned_v2`, binary `opt5_final`, 5 stopped seeds × 60 s, interleaved; unpinned arms allowed CPUs 0–15):
| arm | walk / stop / fall | request → publication P50 / P99 / P99.9 / max [ms] | > 20 ms | control tick P99 per run, max; ticks > 1.5 ms |
|---|---|---|---|---|
| unpinned RTI-1 | 0 / 5 / 0 | 5.49 / 8.09 / 11.46 / 24.31 | 2 | 0.51–1.28 ms, 1.84 ms; 24 |
| unpinned RTI-2, serial | 5 / 0 / 0 | 11.58 / 14.86 / 19.36 / 32.78 | 13 (0.09 %) | 0.45–0.78 ms, 2.62 ms; 8 |
| unpinned RTI-2, 3 threads | 5 / 0 / 0 | 10.17 / 14.79 / 16.49 / 20.90 | 3 | 0.64–1.28 ms, 2.08 ms; 81 |
| pinned RTI-2, 3 threads | 5 / 0 / 0 | 8.94 / 11.73 / 12.84 / 14.80 | 0 | 0.53–0.61 ms, 0.98 ms; 0 |

**Walk matrix with RTI-2** (`scripts/mpc_walk_matrix.sh`, ground truth and EKF, lockstep): every scenario ends within 1 mm of the RTI-1 run, with 0 rejected plans (RTI-1: up to 9 on ground truth, 14 on the EKF), 0 WBC failures, supervisor nominal.

**Sustained lateness** (MPC worker pinned to the 2.5 GHz LP-E core 14, RTI-1 ≈ 29 ms per request, seeds 133 and 184, 60 s): baseline (late policies always activated) stop / stop at x 0.17 / 0.16 m, supervisor nominal; lateness bound 10 ms: fall at 2.8 s / joint-hold fallback (1700 expired); **revised bound (policy validity, 80 ms): stop at 3.23 m / walks 60 s (5.79 m)**, supervisor nominal, 1 expired (the cold start) and ~2000 late policies per run.

## Longer runs, combined disturbances, time-varying biases (2026-12-14; D-057; laptop, lockstep, RTI-2 default, EKF)
Sensor axis 300 s (seeds 401–420): 20 / 0 / 0, 0 rejected plans. Combined axis 60 s (seeds 401–450): 50 / 0 / 0. Bias random walk at 1× and 10× the EKF's assumed densities, 300 s: 20 / 0 / 0 each, 0 rejected plans, max tilt 0.113 / 0.122 rad. Parallel sweeps (12 jobs): their MPC times are not latency evidence.

**Serial RTI-2 margin (the shipped default; D-053 review; `bench_results/lat_final/serial_margin`, 5 stopped seeds × 60 s, realtime, binary `opt5_final` with `config_rti2`; thread placement sampled every 0.2 s from /proc):**
| arm | walk / stop / fall | request → publication P50 / P99 / P99.9 / max [ms] | > 20 ms (late, activated) | control tick P99 per run; ticks > 1.5 ms | placement (share of samples on P-cores) |
|---|---|---|---|---|---|
| worker pinned to E-core 8, control thread on P-core 3 | 5 / 0 / 0 | 15.07 / **19.53** / 25.14 / 34.12 | 97 (0.66 %) | 0.43–0.51 ms; 0 | worker 0.00, control 0.99 |
| unpinned, repetition 1 | 5 / 0 / 0 | 11.66 / 15.33 / 18.67 / 34.00 | 12 (0.08 %) | 0.59–1.21 ms; 35 | worker 0.98, control 0.12–0.58 |
| unpinned, repetition 2 | 5 / 0 / 0 | 11.66 / 14.90 / 16.90 / 31.08 | 8 (0.05 %) | 0.65–1.32 ms; 101 | worker 0.98, control 0.11–0.50 |
| unpinned, repetition 3 | 5 / 0 / 0 | 11.63 / 15.08 / 19.48 / 34.61 | 12 (0.08 %) | 0.65–1.26 ms; 45 | worker 0.97–0.99, control 0.11–0.64 |
- The default meets P99 < 16 ms only because the OS places the worker on a P-core (it did, 97–99 % of the time); pinned to an E-core it does not (19.5 ms). The margin is about 1 ms.
- The control thread, unpinned, ran mostly on E-cores and had 35–101 ticks over 1.5 ms per 150 000 (P99 still ≤ 1.32 ms); unpinned RTI-1 had 24 (`unpinned_v2`). Pinning the control thread to a P-core removes them (E-core arm: 0).

**RTI-2 safety and disturbance re-validation** (promoted configuration, lockstep, `bench_results/reval_rti2`; RTI-1 re-run on the same binary, `bench_results/reval_rti1`, 2026-12-15): packet faults: same outcome, final mode and fall at each of the 270 runs (108 escalated, 43 falls in both); foot lifts standing identical, walking (D-051 recovery) 1/3/5/6 falls against 2/3/5/7 at 150/180/220/250 N (4 onsets better, 2 worse: 220 N onset 5, 250 N onset 4; not a significant difference); push comparison identical stand/fall outcome for every push; KF walk matrix all pass, 0 rejected plans. Against the older log `r12_packet_faults.txt` (6b64c4a) one walking onset differs for both arms: at 4.20 s the joint hold that collapses about 3 s later now ends in Damping about 0.15 s before the fall (escalation "latency" 2698–2984 ms in the sweep table). `c5ec2b6` gives the same times, so it comes from the D-050–D-052 supervisor, not from D-053 or RTI-2. Hot-package timing run: started at 58 °C (not hot), P99 14.82 ms, 0.04 % late.

## Laptop deployment over DDS: end-to-end timing (2026-12-16; D-067, D-070)
**Conditions.** Core Ultra 7 255H (6 P-, 8 E-, 2 LP-E-cores), Linux 7.1.1 PREEMPT_DYNAMIC, ordinary priority, no pinning, laptop otherwise idle, loopback DDS (CycloneDDS 0.10.2). Binaries of commit 06d0309 (`bench_results/d70/bin`, SHA256SUMS there), `deployment/laptop_v2` (RTI-1, serial MPC, weighted WBC, Euler, EKF; `laptop_v1` is the same within noise), sensor noise and biases, seed 1001, one 10 min run each; the simulated robot is a second process. Logs of both sides on one monotonic clock, `scripts/hw_timing_report.py`. Not in these numbers: a real network, the robot's firmware and motors.

**Rate, counted by the robot** (commands received per 2 ms slot of the robot's clock): walking 499.95 Hz (the robot's clock was set 100 ppm slow) and standing 500.00 Hz; **missing commands 0.0003 %** each (1 of 299 000); longest gap between two commands 4.1 and 3.9 ms; none over 5 ms. |controller time − host time| ≤ 1.45 ms, drift over 10 min < 0.02 ms.

| [ms], walking 0.1 m/s, 10 min | P50 | P95 | P99 | P99.9 | max |
|---|---|---|---|---|---|
| state sent → received (DDS) | 0.15 | 0.47 | 0.63 | 0.79 | 1.04 |
| received → control tick starts (scheduling) | 0.02 | 0.26 | 0.35 | 0.45 | 1.98 |
| control tick (estimator, WBC, supervisor) | 0.42 | 0.92 | 1.22 | 1.50 | 2.59 |
| … of it the WBC | 0.35 | 0.84 | 1.12 | 1.37 | 2.52 |
| command handed to the writer thread (scheduling) | 0.02 | 0.21 | 0.32 | 0.41 | 1.11 |
| certification | 0.01 | 0.02 | 0.02 | 0.04 | 0.24 |
| certified → received by the robot (DDS) | 0.20 | 0.53 | 0.66 | 0.83 | 1.41 |
| **state sent → its command received** | **0.96** | **1.59** | **1.94** | **2.45** | **3.51** |
| MPC: request → publication | 7.21 | 9.45 | 10.47 | 11.98 | 13.40 |
| … waiting for the worker thread (scheduling) | 0.08 | 0.15 | 0.16 | 0.31 | 1.23 |
| … computing | 7.13 | 9.37 | 10.40 | 11.86 | 13.29 |
| publication → used by the control thread | 1.11 | 1.94 | 2.10 | 2.32 | 2.60 |

| per 10 min | walking | standing |
|---|---|---|
| MPC requests over 20 ms (deadline) | 0 of 29 903 | 52 of 29 900 (0.17 %; the longest 26.6 ms) |
| plans late / expired / rejected | 0 / 0 / 151 | 61 / 0 / 0 |
| control ticks longer than 2 ms | 8 | 2 |
| observations lost / overwritten before use; ticks on an old state | 0 / 10; 10 | 0 / 5; 5 |
| WBC failures; safety transitions | 0; none | 0; none |

Rejected plans (0.5 % of the requests) are the known RTI-1 behaviour (D-053); the previous plan stays in force. The same numbers for `laptop_v1`: 0.0010 and 0.0007 % missing, 0 and 27 requests over 20 ms, 138 and 0 rejected.

**Sustained MPC load** (`g1_mpc_sim --realtime`, RTI-1 serial, pinned, 15 min, 44 600 requests): P50 6.1, P95 7.2, P99 7.8, P99.9 8.9, max 16.7 ms; none over 20 ms; 318 rejected plans (3 bursts of three or more); no thermal throttling, median 3.2 GHz.

**Integrators and warm start:** D-066 and D-059.
