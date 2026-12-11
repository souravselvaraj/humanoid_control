# Decisions

Each entry records the decision, the evidence behind it, the rejected alternatives, and when to revisit it. Entries are append-only. A superseded decision is marked as such, not deleted.

## D-001 Separate centroidal NMPC and torque-level WBC (2026-12-11, user decision)

**Decision.** A kinematic-centroidal NMPC over all 23 joints (50 Hz initially) is paired with a separate full-rigid-body weighted-QP WBC (500 Hz). They are independent modules joined by a policy interface (PLAN.md §5).

**Rejected:**
- Unified full-order MPC. It may come later as an M14 research backend.
- Forking legged_control / OCS2:
  - It depends on ROS.
  - OCS2's `SqpSolver` silently drops inequality constraints (§D-002 evidence).
  - Its base orientation uses ZYX Euler angles.

## D-002 CPU-first multiple-shooting SQP over HPIPM; GPU evidence-gated (2026-12-11)

**Decision.** A minimal in-house SQP (manifold retraction, Gauss–Newton, ℓ1-merit line search, RTI). The QPs are solved by HPIPM's structure-exploiting IPM with all constraints explicit. GPU acceleration (M10) is adopted only on measured end-to-end benefit, judged on the Jetson.

**Evidence.** Source-level review of these repositories (commits below). Findings:
- None of the GPU MPC projects enforces hard friction/CoP constraints at humanoid scale.
- OCS2 `SqpSolver` never passes inequalities to HPIPM.
- M0 measurements (BENCHMARKS.md):
  - FP64 is 1/58 of FP32 on the laptop GPU.
  - A GPU launch-plus-synchronize round trip costs 6.3 µs.
  - A BLASFEO 35×35 Cholesky takes 0.54 µs on one CPU core.

| Repository | Commit | License | Verdict |
|---|---|---|---|
| qiayuanl/legged_control | a7f381c0 | BSD-3 | Conceptual reference only |
| leggedrobotics/ocs2 | 26386754 | BSD-3 | Not used; inequalities dropped in SQP |
| manumerous/wb_humanoid_mpc | 6fb34bb9 | BSD-3 | Conceptual reference (6D wrench + CoP) |
| A2R-Lab/MPCGPU | 3a55f78f | MIT | Rejected: iiwa-only, no inequalities, Euclidean update |
| A2R-Lab/GRiD | feb1fee8 (v0.7.5) | MIT | Gated candidate for GPU dynamics (floating base exists) |
| A2R-Lab/GATO | 60a9597c | MIT | Design reference; floating base only at N=16 |
| iit-DLSLab/mpx | 76ac4024 | BSD-3 (submodule unlicensed) | Rejected: JAX, penalties |
| google-deepmind/mujoco_mpc | ff572a21 | Apache-2.0 | Not used (contact-implicit, no hard cones) |
| jrapudg/RTWholeBodyMPPI | 55e6dc35 | MIT | Possible future warm-start/contact explorer |
| giaf/hpipm | d4b267ba (0.1.4) | BSD-2 | **Adopted** |
| giaf/blasfeo | 5cb0a065 (0.1.4.3) | BSD-2 | **Adopted** |
| Simple-Robotics/proxsuite | v0.8.4 | BSD-2 | Adopted for cross-checks; WBC candidate |
| Simple-Robotics/aligator | 12445754 | BSD-2 | Not used (AL feasibility only at convergence; heavier deps) |
| acados/acados | 49c5186b | BSD-2 | Not used (no manifold support) |
| unitreerobotics/unitree_mujoco | 1eb6642e | BSD-3 | DDS plumbing tests only |

**Rejected:**
- A GPU-first SQP.
- Forking MPCGPU.
- MPPI or iLQR as the main solver: no hard constraints.
- cuDSS for single-problem latency: proprietary, CUDA ≥ 12, no small-KKT latency data.

**Revisit** in M10, using profiling data from the working CPU controller.

## D-003 C++17 (2026-12-11)
**Decision.** C++17 everywhere, CUDA included. **Rationale:**
- The G1 Jetson likely runs JetPack 5 (nvcc 11.4, gcc 9; unverified), and nvcc 11.4 does not support C++20.
- Pinocchio 4 requires at least C++17.

**Revisit** once the Jetson toolchain is verified.

## D-004 Dependency pinning: uv.lock plus CMake pins (2026-12-11)

**Decision.**
- **uv.lock pins** CMake 4.5.1, Ninja 1.13.2, and the C++ cmeel wheels: libpinocchio 4.1.0 with its Boost 1.90, urdfdom and coal dependencies, Eigen 3.4.1 and ProxSuite 0.8.4. The lock covers linux x86_64 and aarch64.
- **FetchContent pins**, by commit SHA or URL+SHA-256: BLASFEO, HPIPM, MuJoCo, GoogleTest, and the unitree_rl_gym meshes.
- Python is used only at configure time, to locate the cmeel prefix.

**Findings while setting this up:**
- **Eigen headers.** libpinocchio does not ship Eigen headers. Its cmeel build depends on an unpinned `cmeel-eigen`. *Inference, not verified:* that resolved to 3.4.1, the latest release at build time (3.4.1 was released 2025-10, libpinocchio 4.1.0 in 2026-07). We pin `cmeel-eigen==3.4.1` so our code uses the same Eigen headers. CMake also requires the exact version.
- **Missing config dependencies.** `pinocchioConfig.cmake` needs `urdfdom_headers`, and `proxsuiteConfig.cmake` needs `cereal`. Both appear only in `[build]` extras, so they are pinned explicitly: `cmeel-urdfdom-headers==3.0.0`, which matches the `PINOCCHIO_URDFDOM_HEADERS_*_VERSION=3.0.0` recorded in the exported targets, and `cmeel-cereal==1.3.2`.
- **ProxSuite component.** Only the scalar `proxsuite` component is requested. The vectorized components need simde, which is unused.

## D-005 Robot model files: G1 23-DoF rev_1_0 from unitree_rl_gym @276801e (2026-12-11)

**Decision.**
- The committed URDF and MJCF are byte-identical to upstream (BSD-3). Provenance is in `robots/g1_23dof/SOURCE.md`.
- The default revision is rev_1_0, which Unitree marks "up-to-date". **The physical robot's revision is unverified.** The controller must check `LowState.mode_machine` (4 = rev_1_0) together with a model checksum. The revision is never inferred from the simulator.
- unitree_mujoco's 23-DoF MJCF is the *old* revision but publishes `mode_machine=4`, so it is not used as a rev_1_0 model.

**Correction made in M0.** The planning-time claim that all MJCF mesh geoms are visual-only was **wrong**. Of the 47 mesh geoms, 20 are collision geoms. Meshes are therefore required in simulation. CMake fetches them from the pinned archive (SHA-256 verified); they are not committed.

**Known model facts that later milestones must handle:**
- The MJCF `<motor>` actuators have no `ctrlrange`, so the plant applies unlimited torque. The motor emulation (M3) must apply limits.
- There are no armature values in the URDF.

## D-006 MuJoCo 3.17.0 instead of 4.x (2026-12-11)

**Decision.** Use the last 3.x release, the official prebuilt tarball with SHA-256.

**Rationale.** 4.0.0 (2026-11-06) is a new major version with breaking changes (flex/composite, viewer replaced by Studio). It is about a month old.

**Revisit** after M4 if a 4.x feature is needed.

## D-007 No `-march=native` while using the prebuilt libpinocchio (2026-12-11)

**Decision.** All code is compiled for the baseline ISA.

**Verified (M0):** `objdump -d` of the wheel's `libpinocchio_default.so` finds no AVX (`%ymm`) and no FMA instructions, so it is a baseline-ISA (SSE2) build.

**Rationale.** `pinocchio::Model` and `Data` contain fixed-size Eigen members whose alignment and layout depend on vectorization flags. Compiling our code with AVX flags against a baseline-ISA libpinocchio would be an ODR/ABI violation.

**Consequence**, measured in M0: Eigen dynamic-size GEMM reaches about 22 GFLOP/s, against 63–67 GFLOP/s for BLASFEO on the same core. Performance-critical dense linear algebra therefore goes through BLASFEO/HPIPM.

This also biases the M4 WBC solver comparison: ProxQP is Eigen code at the baseline ISA, HPIPM-dense uses AVX2 BLASFEO (PLAN.md §6.7).

**Revisit** if WBC (Eigen-heavy) timing is insufficient. The option then is to build Pinocchio from source with matching flags, a pinned source build.

## D-008 `EIGEN_DONT_PARALLELIZE` for all project targets (2026-12-11)

**Evidence.** `pinocchio::pinocchio` propagates `OpenMP::OpenMP_CXX` (`-fopenmp`). With `_OPENMP` defined, Eigen parallelizes large dynamic-size products. In M0 a CPU-pinned benchmark stalled: an OpenMP thread team was oversubscribed on one core, and each product took about milliseconds instead of about 10 µs.

The prebuilt libpinocchio, coal and parser libraries import no OpenMP symbols (checked with `nm -D`).

**Decision.** `add_compile_definitions(EIGEN_DONT_PARALLELIZE)` at the top level, plus a test asserting `Eigen::nbThreads() == 1`. Our code does not use OpenMP.

## D-009 BLASFEO configuration (2026-12-11)

**Decision.**
- `TARGET=X64_INTEL_HASWELL` on x86_64; BLASFEO's own configure probe passes on this CPU.
- `TARGET=ARMV8A_ARM_CORTEX_A76` on aarch64 (closest to the Orin's Cortex-A78AE; to be benchmarked).
- `LA=HIGH_PERFORMANCE`, `MF=PANELMAJ`.
- `BLAS_API=OFF`, so standard BLAS symbols are not exported (this avoids symbol clashes).
- HPIPM `TARGET=AVX` on x86_64 and `GENERIC` on aarch64.

## D-010 Laptop CUDA toolchain (2026-12-11)

**Decision.**
- **Installation.** CUDA 12.9.1 (nvcc 12.9.86, cudart, CCCL) from NVIDIA redistributable archives, installed in user space (`.toolchains/`, gitignored) by `scripts/fetch_cuda_redist.sh`. The script verifies SHA-256 against NVIDIA's manifest. No sudo.
- **Runtime.** CUDA runtime is linked statically, so only the driver is needed at runtime.
- **Compilation.** `CMAKE_CUDA_ARCHITECTURES` is 120 on the laptop and 87 on Orin. **No fast-math flags.**

**Rejected:**
- apt install: needs sudo.
- Full runfile: about 5 GB.
- pip CUDA wheels: their split layout is fragile for CMake.

## D-011 HPIPM configuration: BALANCE mode, tolerances 1e-8, equalities as masked lb = ub rows (2026-12-11, M1)

**Evidence.** Measured on random feasible structured QPs, including the humanoid-shaped stage (nx = nu = 35, 32 one-sided cone rows, 12 stance equalities, contact schedule):
- **SPEED:** fails with MinStep on every problem containing lb = ub equality rows (stationarity stuck at 0.1–2.8). It converges only when there are no equality rows.
- **BALANCE / ROBUST:** converge at tolerance 1e-8 in 14–20 iterations.
- **Tolerance 1e-10:** beyond attainable accuracy for lb = ub pairs, because both slacks go to zero. Each mode failed on at least one case, and the final iterate degraded (stationarity up to 2.4e2).

**Decision.**
- Mode BALANCE. All four tolerances (stat, eq, ineq, comp) default to 1e-8.
- The mode and iteration cap are construction-time parameters, because they change the workspace layout.
- Equalities are two-sided rows with masks, which allows mode changes without reallocation.
- HPIPM's `reduce_eq_dof` was rejected: it eliminates equality-bounded variables by changing dimensions, so every contact-mode change would require a reallocation.
- x0 is eliminated rather than fixed with lb = ub (MATHEMATICS.md §3).

**Acceptance rule (everywhere).** HPIPM status Success **and** the independent `KktChecker` passes. A returned vector is never valid by itself: a MaxIterations iterate showed stationarity of 2.4e2.

## D-012 Nearly dependent stage equalities: detect and mask before solving (2026-12-11, M1)

**Evidence.** One stance equality row duplicated with 1e-8 noise (consistent right-hand side). HPIPM fails in **every mode**: MaxIterations or MinStep, with stationarity about 1e15. The multiplier split between the two near-identical rows is undetermined and diverges.

This is the M7 risk: straight-knee stance rank loss and redundant contact rows.

**Decision.** `ocp::maskDependentEqualityRows`:
- runs a per-stage column-pivoted QR of the active equality rows [C D];
- uses rank threshold |R_ii| ≤ 10⁻⁶ |R_00|;
- deactivates the dependent rows through masks, with no dimension change.

The dropped rows must be checked on the solution, because they are only redundant if consistent. In the test, exactly one row per stance stage is dropped, HPIPM converges, and the dropped rows hold to ≤ 1e-6.

**Open** (M6/M7):
- The routine currently allocates.
- Its use inside the SQP loop and the threshold choice for real centroidal constraints are to be decided with actual Jacobians.
