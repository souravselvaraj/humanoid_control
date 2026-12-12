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

## D-013 SQP globalization details (2026-12-11, M1)

**Decision.** Three rules, each prompted by a measured failure:
- **ℓ1-merit penalty: Powell's update** μ_k = max(μ_min, κ‖λ‖, ½(μ_{k−1} + κ‖λ‖)), reset every solve. **Evidence:** a monotone μ inflated by a poor initial guess (6.8e6) dominated the merit's rounding noise until the end of the solve.
- **Armijo noise allowance** 100·ε·(magnitude of the summed merit terms). **Evidence:** without it the line search failed at stationarity of about 3e-6, because merit differences were at the 1e-12 relative level.
- **Rejected steps.** If no step is accepted the solve fails with `LineSearchFailure`. Steps are never forced.

**Bug fixed in M1.** The NLP residuals recomputed soft slacks without masks and reported a fictitious relaxation of about 1. The true relaxation in that test was 0.0995, matching the rollout.

## D-014 Hard versus relaxed state constraints in SQP (2026-12-11, M1)

**Evidence.** From an unholdable state (pendulum at π − 0.4 with u_max = 2), the first linearized QP with hard state constraints is infeasible. HPIPM reports MinStep, and the SQP correctly returns `QpFailure` without publishing.

With exact-ℓ1 soft state constraints the SQP converges and reports the relaxation it needed. Inputs stay hard.

**Decision.** This confirms PLAN.md §6.4. MPC *state* constraints such as joint position limits are relaxed with exact-ℓ1 slacks, explicitly reported and bounded by the policy-acceptance rule. *Input* constraints (cones, velocity limits) stay hard. The cost is more IPM iterations (D-013 measurement), budgeted in M7.

## D-015 HPIPM primal-dual warm start: not used (2026-12-11, M1)

**Evidence.** Receding-horizon sequences with x0 perturbed per solve (`bench_m1_ocp_qp`, humanoid-shaped QPs):
- **Primal-dual warm start (HPIPM `warm_start = 2`):** accepted on 0.2% of solves at nx = nu = 24, N = 10, mostly MinStep. P95 rose to 29 ms (iteration cap).
- **Primal warm start:** reduced mean IPM iterations from 15.6 to 13.1, with 100% accepted.
- **Likely mechanism:** lb = ub equality rows have both slacks ≈ 0, which HPIPM clips to 0.1, while each one-sided multiplier is individually large. The warm start therefore lies far from the central path. HPIPM's source carries the TODO "lam and t on relaxed central path instead of clipping".

**Decision.**
- Warm starts use `WarmStart::None` or `Primal` only.
- `PrimalDual` stays in the wrapper for experiments; the checker rejects its failures. It is not used by the SQP.
- **Revisit** only with a central-path-consistent dual initialization.

## D-016 M1 performance diagnosis: the cost is the inequality-constrained QP, not overhead (2026-12-11)

Evidence is in BENCHMARKS.md, "M1 performance investigation".

**Breakdown.** In a warm RTI tick, HPIPM's `d_ocp_qp_ipm_solve` is 87–90% of the time; it runs 13–14 IPM iterations (commit `e77e81e`).
- On identical data, our wrapper and raw HPIPM give the same solve time. Validation and copying add 1–2%.
- The rest of the SQP (evaluation, linearization, independent KKT check, line search, residuals) is the remaining 10–13%.
- There is no workspace reallocation (0 heap allocations per solve) and no numerical differentiation.
- Builds are `-O3 -DNDEBUG`, with BLASFEO on X64_INTEL_HASWELL kernels.

**Comparison with OCS2.** OCS2's SQP (`ocs2_sqp` @2638675, `HpipmInterface.cpp:252–284`) gives HPIPM no box or inequality rows. Inequalities are relaxed-barrier cost terms; equalities are projected out. Its subproblem is therefore an unconstrained LQ, one Riccati pass. On our data the equivalent subproblem solves in 0.10–0.52 ms, against 5–31 ms for our hard-constrained QP: **50–60×**.

**Implications for the alternatives.**
- **acados:** calls the same HPIPM on the same constrained QP, so it would not change this. Its default partial condensing measured 1.5–3.5× *slower* here (nx = nu).
- **Extracting OCS2's SQP core:** it is fast only because it does not solve the constrained QP.

**Per-iteration cost (part C, corrected after review).** A BALANCE IPM iteration on our constrained QP costs 3.6–4.4 unconstrained-Riccati-equivalents. About 1 iteration in 5 falls back from Cholesky to an LQ factorization, and there are about 0.33 iterative-refinement steps per iteration. Both are *required* for accuracy with lb = ub equality pairs: disabling either gives 0% acceptance. With the equalities projected out, the cost is 1.5–2.0 per iteration and no fallbacks occur.

A hard-constrained RTI tick is therefore about 16–18 × 2–4 ≈ **30–70 Riccati-equivalents**, or about 30–35 after projection. An OCS2-style subproblem needs about 1.

**Open (architectural decision required).** The options, their measured or inferred costs, and the experiment that decides each are in BENCHMARKS.md, "Architectural decision required". **M2 does not start until this is decided.**

## D-017 O1 / O2 / O3 comparison: protocol and decision rule, fixed before the runs (2026-12-11)
The user requested this comparison after D-016. Option O3 (OCS2-style relaxed barriers in the MPC) is a **reference only**. It cannot be selected without the user's explicit decision, because it does not enforce the inequalities (PLAN.md §6.4).

**Options as implemented.**
- **O1:** SQP with `QpStrategy::ProjectEqualities` (MATHEMATICS.md §6). HPIPM BALANCE on the reduced QP.
- **O2:** `NlpIpmSolver`, experimental (§8).
- **O3:** SQP with `ProjectEqualities` on `test::RelaxedBarrierOcp`. Barrier parameters: OCS2 default (μ 0.1, δ 5) plus a sweep.

**Same judge for all three.**
- O1 and O2 use the same NLP KKT residuals and tolerances.
- All three are evaluated by `test::evaluateOriginal` on the original problem: defects, equality and inequality violation from h(x,u).
- O3's convergence on its penalized problem is never reported as feasibility.

**Unit of comparison.**
- **Closed loop (pendulum, impulse kick).** For each option, take the cheapest per-tick budget that survives the kick with no original-constraint violation above 1e-6 on the plant trajectory. Compare complete tick latency at that budget (median, P99), alongside derivative evaluations per tick.
- **Synthetic humanoid-shaped problems.** 24/24 and 35/35, N 25 and 50, dense and structured equality rows. Measure:
  - warm RTI ticks with the contact schedule moving every tick, so O1's in-place re-creation is included;
  - cold full convergence;
  - tick cost split into solver work + n_eval × t_eval. Evaluation is cheap here and expensive with Pinocchio; the transferred figure is inferred, not measured.
- **O2 barrier policies.** Keep μ (target 1e-9), reset to 1e-2 every tick, and fixed 1e-2 / 1e-4 (OCS2 restarts at 1e-2 and stops at 1e-4).

**Decision rule.** An option is a clear winner only if all of the following hold:
1. At matched outcome it is ≥ 2× faster in P99 tick latency than the other hard-constraint option on the pendulum kick scenario **and** on the 35/35 synthetic RTI (N = 25 and 50).
2. It meets the same NLP and original-problem acceptance criteria.
3. It has no unexplained failures.

Otherwise there is **no clear winner**. Per the user's instruction, the next step is then a minimal physically representative G1 centroidal standing problem, before more solver development. All latencies are laptop-only and preliminary; the 16 ms P99 target is a Jetson target and is not assessed here.

## D-018 Outcome of the O1 / O2 / O3 comparison: no winner on synthetic data; decide on the G1 problem (2026-12-12)
The evidence is in BENCHMARKS.md, "O1 / O2 / O3 comparison" and "Fair-comparison reruns". The rule is D-017.

**History.** A first version of this decision (commit `19cdb86`, not pushed) selected O1. A review found the comparison unequal:
- O1 was allowed to reject infeasible ticks and hold the input, while O2 had to publish every iterate.
- O2 entered the measured window unconverged.
- The moving-schedule mode is a worst case for a warm-started interior point.

The reruns corrected these. **Read literally, D-017 gives no clear winner.** No option met the plant-violation condition. At matched closed-loop outcome O2 was 1.6× faster in P99 (pendulum kick, gated RTI-10 against O1 RTI-2), below the 2× threshold.

**Owner decision (2026-12-12).** Do not reject O2 for missing the 2× threshold; a 1.6× edge at comparable closed-loop performance may matter on the Jetson. Neither solver has shown physical feasibility: O1's RTI dynamics defects and O2's inequality violations must be evaluated in physical units on the real robot problem. Synthetic experiments stop here.
- **O1** (SQP + projected HPIPM) is the working baseline. `QpStrategy::ProjectEqualities` is its default for the MPC; Full remains the reference.
- **O2** (`NlpIpmSolver`) is the experimental performance candidate. Measured weaknesses:
  - steps truncated to 1e-5…1e-3 after contact-schedule changes;
  - inequality violations of 2e-3…0.16 in RTI with a fixed schedule;
  - no elastic mode.
  
  Its per-iteration work is about 85 % stage-wise and parallel (inferred to be the better multithreading/GPU target; not measured). No GPU work yet.
- **O3** (relaxed barriers) is the reference only.
- **Next:** the minimal G1 centroidal standing problem, which needs model work from M2/M3. The solver decision is made on its physically representative results.
- **No further general-purpose solver development.** Recovery (elastic mode) and the adaptive budget stay as measured prototypes until the robot problem shows they are needed.

## D-019 Minimal G1 standing problem: modelling choices and deviations (2026-12-12)
**Purpose.** Compare O1 / O2 / O3 on a physically representative problem (owner request, D-018). The formulation is MATHEMATICS.md §9.

**Choices not fixed by PLAN.md**, each an assumption to verify:
- **Friction coefficient μ = 0.6** (rubber on a hard floor; not measured). A sensitivity check with μ = 0.4 is part of the benchmark. The inscribed pyramid uses μ/√2.
- **Sole rectangle:** PLAN §6.3 simulation geometry (X = 0.085, Y = 0.025, margin 0.85). Not measured on the robot.
- **Standing posture:**
  - hip pitch −0.25, knee 0.5, ankle pitch solved by forward kinematics so that each sole is flat; all other joints 0;
  - base height from the sole height;
  - a reference choice, not a robot parameter.
- **Stance stabilization gain:** K_c = 10 s⁻¹.
- **Cost tolerances** σ: momentum 0.05 m/s and 0.05 m²/s, base position 0.01 m, base orientation 0.05 rad, joints 0.2 rad, forces 50 N, torques 5 N m, joint velocities 1 rad/s.

**Deviations from PLAN.md**, temporary and for this comparison only:
1. **Joint position limits are hard** for all options. PLAN §6.4 specifies exact-ℓ1 softening, but O2 has no soft rows. In standing the limits are far from active; the benchmark reports their distance.
2. **The closed-loop "plant" is the centroidal model itself** (Euler, 10 substeps per MPC step) with injected disturbances. MuJoCo needs the WBC to apply centroidal plans (M4/M5). Disturbance-recovery and contact-transition results are therefore model-based only.
3. **No Pinocchio–MuJoCo agreement test yet** (M2 acceptance). Pending.
