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
