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

### Open
- Architectural decision O1/O2/O3 (above).
- Poorly conditioned QPs (7.9% accepted).
- SPEED failing on projected QPs.
- Jetson inspection and benchmarks (still blocked: no access).
