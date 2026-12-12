# Progress

## M0 — Environment and feasibility (2026-12-11)

**Status:** complete on the laptop. **Jetson items blocked: no access yet.** Per PLAN.md, this does not block CPU development.

### Done

**Inspection and decisions**
- Laptop environment inspected: CPU/GPU, kernel, toolchain, existing libraries (PLAN.md §2).
- Architecture research at source level, with commits recorded (DECISIONS.md D-002).

**Pinned build environment** (D-004 … D-010)
- uv.lock: CMake 4.5.1, Ninja, libpinocchio 4.1.0, Eigen 3.4.1, ProxSuite 0.8.4.
- FetchContent pins: BLASFEO 0.1.4.3, HPIPM 0.1.4, MuJoCo 3.17.0, GoogleTest 1.17.0, G1 meshes.
- User-space CUDA 12.9.1.

**Smoke tests:** 9/9 pass in `dev` and `release-cuda`.
- Pinocchio: G1 rev_1_0 dimensions 30/29/23, joint order, mass vs URDF text, SPD mass matrix, m·I₃ base block, single-threaded Eigen.
- HPIPM: constrained OCP-QP certified two ways — agreement with ProxQP, and an exact active-set KKT solve with multiplier signs.
- MuJoCo: model dimensions, mesh/collision counts, stepping.

**Microbenchmarks** recorded in BENCHMARKS.md.

### Problems found and fixed during M0
1. **Wrong planning claim about meshes.** 20 of the 47 MJCF mesh geoms are collision geoms, not visual-only. Meshes are now fetched (pinned, hashed), and a test pins the counts (D-005).
2. **Pinocchio's target propagates `-fopenmp`.** Eigen then parallelized GEMMs and a pinned benchmark stalled (about ms per product). Fixed with `EIGEN_DONT_PARALLELIZE` plus a test (D-008).
3. **HPIPM `set_all` segfault.** `idxs_rev` must be `NULL` when ns = 0, not an array of NULLs. Found with ASan.
4. **Degenerate test design.** v_min coincided with 8 saturated input steps, so LICQ failed. Parameters changed and documented (MATHEMATICS.md §2).
5. **Wheel packaging gaps.** The cmeel wheels omit Eigen, urdfdom_headers and cereal, which their CMake configs require. All are pinned explicitly (D-004).

### Blocked / open
- **Jetson inspection.** JetPack, CUDA, gcc, core count, FP64 rate and network access are unknown. The read-only command list was sent to the user, and its output is pending.
- **Jetson build and benchmarks.** These need the inspection results and access authorized by the user.
- **Robot revision** (mode_machine) unverified. **Armature values** unknown.

### Next: M1 — minimal CPU optimization
Minimal SQP + HPIPM on a small constrained nonlinear OCP. Independent verification. Synthetic humanoid-sized OCP-QP timing (n_x = n_u ∈ {24, 35}, N ∈ {10, 25, 50, 100}).

## M1 — Minimal CPU optimization (2026-12-11)

**Status:** numerical-correctness criteria pass; performance investigated. **Blocked: architectural decision on the MPC QP strategy** (BENCHMARKS.md, "Architectural decision required"). M2 is not started, as instructed.

### Correctness (all tests pass)
- **Unit and integration tests:** 41 across 9 executables.
- **QP layer:**
  - LQR matches the analytical Riccati solution, including the costate and HPIPM's exported P and K.
  - Random asymmetric constrained QPs agree with ProxQP.
  - Masked rows are verifiably ignored.
  - A mode switch reuses the solver.
  - Humanoid-shaped equalities agree with ProxQP.
  - Dependent-equality compression is verified.
  - All failure paths are tested.
  - Zero heap allocations.
- **SQP:**
  - All Jacobians are finite-difference validated, including the SO(3) difference Jacobian.
  - It converges to the QP solution in one step on QPs.
  - Pendulum and SO(3) solutions are verified by independent rollouts (states, objective, constraints).
  - Time-varying equalities are enforced.
  - Infeasible problems are never reported as Converged.
  - With soft state constraints, the reported slack equals the measured violation.
  - Warm starts are faster and reach the same solution.
  - RTI reports its residuals.
  - Zero heap allocations.

### Bugs found and fixed in M1
- `idxs_rev` must be NULL when ns = 0 (HPIPM segfault).
- Degenerate LICQ test design.
- **The NLP residuals ignored masks for soft slacks.**
- Armijo noise near convergence (D-013).
- Monotone penalty inflation (Powell update, D-013).
- Units, guess and allocation-accounting bugs in the benchmarks themselves; all documented.

### Performance findings (D-015, D-016, BENCHMARKS.md)
- **No unexplained overhead.** Our wrapper equals raw HPIPM on identical data, and the SQP's own work is 10–13% of a tick.
- **The cost is the inequality-constrained QP:** 16–18 IPM iterations × about 4 Riccati-equivalents. The second factor comes from lb = ub equality pairs and is removable by projection.
- **OCS2's SQP never gives HPIPM inequalities.** Its subproblem costs 0.09–0.52 ms on the same data.
- **One SQP iteration per tick is insufficient after large disturbances** (pendulum: RTI-1 falls, RTI-2 matches converged SQP).

### Open (superseded below)
- ~~Architectural decision O1/O2/O3~~ → D-018.
- ~~Poorly conditioned QPs (7.9% accepted)~~ → benchmark-design error: the sampled QPs were infeasible (ProxQP confirms); resolved.
- ~~SPEED failing on projected QPs~~ → re-evaluated; not reliable, not adopted.
- Jetson inspection and benchmarks (still blocked: no access).

## M1 follow-up — O1 / O2 / O3 comparison (2026-12-11)
**Status:** done on the laptop. Decision recorded in D-018: **O1 selected**, and the **latency target is not met**. M2 is not started; it awaits the owner's go-ahead, because the next step (G1 standing problem) needs M2/M3.

### Implemented (all tested; 70 tests pass)
- **O1 `EqualityProjection` + `ProjectedHpipmSolver`:**
  - rank-revealing elimination with redundant / state / inconsistent classification;
  - primal and dual recovery, certified on the full QP;
  - in-place HPIPM re-creation for changing dimensions, allocation-free;
  - selected in the SQP by `QpStrategy::ProjectEqualities`.
- **Structure-preserving Ruiz scaling** (`QpScaling`, `ScaledBackend`). Optional and off: the measurement shows no benefit in original units.
- **Adaptive real-time iteration budget** (time cap, iteration cap, residual trigger, `StopReason`) in the SQP and O2.
- **O2 `NlpIpmSolver`** (experimental): NLP primal-dual interior point with barrier condensing, O1 projection, one Riccati per Newton step, and SQP-identical acceptance.
- **O3 reference** `test::RelaxedBarrierOcp`, and the solver-independent judge `test::evaluateOriginal`.
- **Benchmarks:**
  - `bench_m1_scaling`: conditioning, scaling, SPEED, seed-11 diagnosis;
  - `bench_m1_options`: pendulum closed loop with elastic-recovery prototype, synthetic moving schedule, poorly conditioned;
  - `bench_m1_profile` part P.

### Findings (laptop; BENCHMARKS.md)
- **O1 roughly halves RTI latency.** Dense 35/50, fixed schedule: 26.4 → 15.4 ms median, 35.1 → 21.3 ms P99. It also solves nearly dependent equalities that fail in every HPIPM mode on the full QP.
- **Moving schedule (re-creation every tick included):** O1 RTI P99 is 8.2 ms at 35/25 and 22.6 ms at 35/50 (dense), 16.7 ms and 37.5 ms (structured).
- **Correction: the earlier "7.9 % accepted" was not a numerical problem.** The QPs were infeasible.
- **The full-QP path fails 2–55 % on distinct seeds; the projected path 0–3 %.** Projected acceptance is 100 % up to stage-Hessian condition ~1e16, regardless of `reg_prim`.
- **Every O1 RTI QP failure in the synthetic study is genuinely infeasible**, confirmed by ProxQP.
- **O2 fails in real time:** its steps are truncated by fraction-to-boundary. **O3 violates the hard limits by large margins.**

### Bugs found and fixed in this round
- Soft-slack multipliers of removed inactive rows: λ_s = z, not 0.
- The relaxed-barrier decorator cleared masks in place, which leaked into the next evaluation (found by the FD test).
- O2 kept stale slacks and duals for sides reactivated later.
- O2's absolute Newton-step check sat below the rounding floor as λ/s grew. It is now relative to the term magnitude (the NLP test stays absolute).
- Bench bugs: an HPIPM iteration cap below the requested `iter_max`, which invalidated the first synthetic run (discarded, documented); an unscaled x0 perturbation (the 7.9 %).

### Open
- Owner decision: proceed to the G1 standing problem (M2/M3) with O1, and which latency levers to apply first (D-018).
- Elastic recovery into `src/` (prototype only).
- NLP-level convergence on the poorly conditioned family (no option converges to the absolute tolerances).
- Jetson: inspection, build, all benchmarks.

