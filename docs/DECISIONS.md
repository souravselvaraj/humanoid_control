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
- **Friction coefficient μ = 0.6** (rubber on a hard floor; not measured). The inscribed pyramid uses μ/√2. *Correction 2026-12-13:* a sensitivity check with μ = 0.4 was planned here but has **not been run**.
- **Sole rectangle:** PLAN §6.3 simulation geometry (X = 0.085, Y = 0.025, margin 0.85). Not measured on the robot.
- **Standing posture:**
  - hip pitch −0.25, knee 0.5, ankle pitch solved by forward kinematics so that each sole is flat; all other joints 0;
  - base height from the sole height;
  - a reference choice, not a robot parameter.
- **Stance stabilization gain:** K_c = 10 s⁻¹.
- **Cost tolerances** σ: momentum 0.05 m/s and 0.05 m²/s, base position 0.01 m, base orientation 0.05 rad, joints 0.2 rad, forces 50 N, torques 5 N m, joint velocities 1 rad/s. Swing-foot pose (added 2026-12-13, D-020 amendment 1): 5 mm and 0.02 rad.

**Deviations from PLAN.md**, temporary and for this comparison only:
1. **Joint position limits are hard** for all options. PLAN §6.4 specifies exact-ℓ1 softening, but O2 has no soft rows. In standing the limits are far from active; the benchmark reports their distance.
2. **The closed-loop "plant" is the centroidal model itself** (Euler, 10 substeps per MPC step) with injected disturbances. MuJoCo needs the WBC to apply centroidal plans (M4/M5). Disturbance-recovery and contact-transition results are therefore model-based only.
3. **No Pinocchio–MuJoCo agreement test yet** (M2 acceptance). *Resolved 2026-12-13: D-024 and BENCHMARKS "M2".*

## D-020 G1 standing comparison: protocol, fixed before the runs (2026-12-12)
**Additional choices (D-019).** dt = 0.02 s, N = 25 (0.5 s), and terminal-cost factor 10 are choices, not requirements.

**Options and budgets** (small grid):
- **O1:** RTI-1, RTI-2, and adaptive (≤ 4 iterations; residual trigger primal 1e-6, stationarity 1e-3).
- **O2:** 1, 3 and 10 Newton iterations, μ kept between ticks.
- **O3:** RTI-1 with per-group relaxed-barrier parameters taken from wb_humanoid_mpc's G1 centroidal `task.info`:
  - friction μ_b 0.2, δ 5 N;
  - contact moment μ_b 0.6, δ 0.03 N m, also used for the torsion rows;
  - joint limits μ_b 1200, δ 0.1 rad, also used for the velocity limits, which OCS2 has no counterpart for;
  - δ divided by m g for our scaled cone rows; μ_b unchanged.
  
  The mapping is approximate, because the two cost scalings differ. One extra run uses μ_b × 0.1.

**Reference.** The converged O1 closed loop (≤ 50 SQP iterations per tick) in every scenario. If it does not recover, that is a formulation finding and the scenario is not used to compare solvers. The other options are scored by their deviation from it (CoM trajectory RMS), not by final error.

**Plant.** The centroidal model integrated with 10 Euler substeps per MPC step, with the applied input held over the step (D-019 deviation 2). Disturbances are added to h̄.

**Scenarios.**
1. **Cold start:** base offset (2 cm, 1 cm), CoM velocity 0.1 m/s, from the standing reference trajectory.
2. **Quiet standing:** 2 s.
3. **Pushes:** CoM velocity +0.3 and +0.6 m/s along x, and +0.3 m/s along y, at t = 0.2 s; 3 s runs.
4. **Contact transition:**
   - double support for 0–1.0 s;
   - left-foot swing for 1.0–1.4 s (z_ref = 3 cm · sin(π τ/0.4));
   - double support for 1.4–2.5 s.
   
   Mode-consistent per-stage references: in single support, m g on the stance foot with zero torque, and the base-y reference shifted so that the CoM is over the stance foot.

When a stage's contact mode changes between ticks, its wrench guess is reset to that stage's reference, for every option alike.

**Publication gate** (identical for O1, O2, O3, applied to the published plan's stage-0 input and its stages 0–2). A plan is published only if the solver status is usable and all of the following hold:
- stance wrench cone rows violated by ≤ 1 N or 1 N m, i.e. CoP ≤ 1 mm outside the conservative rectangle;
- friction use |f_t| / (μ f_z) ≤ 1, the true Coulomb cone;
- swing wrench ≤ 1 N and 1 N m;
- planned stance-sole velocity at stage 0 ≤ 1 cm/s and 0.05 rad/s;
- joint position limits violated by ≤ 1 mrad, joint velocity limits by ≤ 1e-3 rad/s.

Otherwise the tick counts as **rejected**, and the previous plan's shifted input is applied (PLAN.md fallback).

**Metrics.** Reported separately for the applied input, plan stages 0–2, the full horizon, and the plant:
- dynamics defects by group, in m/s, m²/s, mm, mrad and mrad;
- plant sole drift from the anchor in mm and sole velocity in mm/s, including the first stance stage after the swing;
- CoP margin in mm and friction use;
- joint-limit margin;
- rejections;
- latency median / P95 / P99 / max, including evaluation;
- heap allocations per tick;
- the per-phase timing breakdown.

**Parallelization question.**
- *Measured:* evaluating all stages with 1, 2 and 4 `std::thread`s on distinct P-cores (bench only; no threads in `src/`).
- *Inferred:* the Amdahl bound of each option from the measured serial fraction.

**No winner rule this time.** The owner decides from the physically representative results.

### D-020 amendment 1 (2026-12-13): judge and formulation corrections after the first valid run
These changes were made **after** seeing results, so they are listed here rather than folded into the protocol above. Each applies to every option identically. Evidence, in `docs/benchmark_logs/`:
- item 1: `g1_diag_push_trace_pre55c3881.txt`;
- items 3–5: `g1_diag_pre_swing_cost_pre3e7d22f.txt`, plus parts D and R of `g1_standing_160735b.txt`;
- item 7: `g1_keep_a76e5a5.txt`.

The run they correct is kept as `g1_standing_1b27294_gate_defect.txt`.

1. **The stance gate tested the wrong quantity.**
   - *Old rule:* planned stage-0 sole velocity J v ≤ 1 cm/s.
   - *Why it was wrong:* the formulation's stance rows are stabilized, J v + K_c e = 0. With plant drift e, a consistent plan commands J v = −K_c e.
   - *Evidence:* after the y push, every plan from tick 11 on converged with all QPs solved and stance residual ≤ 2e-16 m/s. Its sole velocity was K_c × drift (2.75 mm → 27.5 mm/s), so the gate rejected feasible plans. The open-loop fallback then let the drift grow: 139 of 150 ticks rejected, and the 106 QP failures of the reference all came after that.
   - *Ungated check:* with the plans applied regardless of the gate, the same reference recovered, with drift going from 2.9 mm to 0.03 mm.
   - **New rule:** the stage-0 stance-row residual |J v + K_c e| ≤ 1 cm/s and 0.05 rad/s. Commanded sole velocity and drift are still reported, as metrics.
2. **Lost runs.** A run stops after 10 consecutive rejections (0.2 s on the fallback) and is reported as lost. Beyond that point the open-loop fallback on the centroidal plant produces meaningless states (metre-scale "drift").
3. **Swing-foot pose tracking cost added** (MATHEMATICS §9). PLAN §4 specified it, but it was missing.
   - *Without it:* the swing sole wandered 126 mm and 0.30 rad (terminal output, not archived) and landed 43 mm and 125 mrad off its anchor.
   - *With it:* 8 mm and 15 mrad at touchdown.
4. **O3 joint-limit barrier weight.**
   - The transplanted μ_b = 1200 moves the problem off its own equilibrium. At exact standing, from gravity compensation, it ends at IterationLimit 200 with:
     - u₀ 144 N and 6.1 rad/s away from u_ds;
     - friction use 0.98;
     - cone violation 2.2 N.
   - The barrier gradient μ/h ≈ 10³ per rad dwarfs the posture weight 1/σ_q² = 25 per rad².
   - **Replacement:** the μ_b × 0.1 sweep is replaced by a *rescaled* variant, μ = (0.01/σ_q²) / max_j |1/(q_j − q_min) − 1/(q_max − q_j)| at the standing posture, which gives 0.159. The barrier gradient at standing is then at most the posture-cost gradient of a 0.01 rad deviation.
   - *Check:* at exact standing the rescaled variant converges in 4 iterations to within 1.0 N, 0.22 N m and 9e-3 rad/s of u_ds.
   - Both variants are reported. The transplanted one is not evidence about relaxed barriers in general.
5. **Findings that do not change the protocol.**
   - **Drift source:** with 10 plant substeps the drift is 2.9 mm; with 1 substep, 0.25 mm. It is mostly the zero-order-hold mismatch of the plant (D-019 deviation 2), not a controller property.
   - **x +0.6 m/s push:**
     - The linear-inverted-pendulum capture offset is 158 mm against a forward support margin of 83 mm, so recovery needs a step.
     - The reference's QP at tick 30 is primal infeasible, independently confirmed: HPIPM reaches MaxIterations, and ProxQP dense detects primal infeasibility.
     - By the protocol this scenario is excluded from the solver comparison. It is a physical limit of a no-step controller.
   - **x +0.3 m/s push:** marginal (79 mm against 83 mm).
6. **Options added after the results** (existing solver settings; no solver change):
   - "RTI-1 full step" for O1 and for the rescaled O3, using `SqpSettings::line_search = false`, which is standard SQP-RTI.
   - *Reason:* part R shows that O1 RTI-1's only failure at the push tick is the merit backtrack. α = 0.5 leaves (1 − α) of the stage-0 stance residual, 0.15 m/s. With two iterations the plan is publishable.
   - O2 with `resetDuals()` at the push tick appears in part R (restart from μ₀ = 1e-2) and in the item 7 policy.
7. **Second rejection policy** (review finding).
   - *Problem:* the default policy re-seeds the guess at the measured state on a rejected tick. That throws away the solver's progress and penalizes options that need several accumulated iterations after a disturbance. D-020 itself fixed only the applied fallback input.
   - *Added:* part K reruns the recoverable pushes with the iterate kept and shifted as on a published tick. O2 calls `resetDuals()` at the first rejection of a streak.
   - The applied fallback input is unchanged, and both policies are reported.

## D-021 Outcome of the G1 standing comparison (2026-12-13; **accepted by the owner 2026-12-13**)
**Evidence.** BENCHMARKS.md "G1 standing comparison"; log `g1_standing_160735b.txt`; protocol D-020 with amendment 1. All results are from the laptop with the centroidal plant (no MuJoCo, no WBC). The Jetson is unmeasured.

**Measured, by option.** Solve time is **not** fed back to the plant, so rows whose P99 exceeds the 20 ms period are not real-time results. That covers the O1 reference, O1 adaptive in the pushes, and O2 with 10 iterations.
- **O1** (SQP + projected HPIPM) is the only option that recovers from both recoverable pushes (x +0.3 and y +0.3 m/s) in real time. All O1 variants recover under the re-seed policy, and O1 RTI-1 (the only O1 variant run in part K) recovers under the keep policy. O1 passes every closed-loop scenario used for comparison. Full-step RTI-1 never rejects a plan, so the rejection policy does not affect it.
  - **Cold start** is not a strength: IterationLimit at 100 iterations, stationarity 5.6e-6, 699 ms. O2 converged in 223 iterations (851 ms); the rescaled O3 converged to its relaxed problem in 13 iterations (45 ms).
  - **RTI-1 with full steps** (standard SQP-RTI, `line_search = false`) has:
    - 0 rejections in all 525 ticks;
    - laptop P99 of 7.6 ms (quiet), 12.0 / 10.4 ms (pushes) and 8.4 ms (step);
    - published-plan stance residual ≤ 8e-5 m/s, cone violation ≤ 3e-13 N, joint-limit violation 0;
    - full-horizon defects ≤ 0.46 mm and 0.82 mrad.
  - **With the merit line search,** RTI-1 rejects 1 tick per push (a backtrack to α = 0.5 leaves half of the stage-0 stance residual) and leaves joint defects up to 15 mrad later in the horizon.
  - **RTI-2** has 0 rejections at P99 ≤ 17.5 ms. **Adaptive ≤ 4** has 0 rejections but P99 up to 32.8 ms.
- **O2** (experimental NLP interior point) is the cheapest per tick only marginally on this problem: 1.13× median against O1 full step in quiet standing, not the 2.4–2.9× of the synthetic study. HPIPM is only 29 % of O1's tick; derivative evaluation dominates.
  - **Re-seed policy:** lost at both recoverable pushes for 1, 3 and 10 iterations.
  - **Keep policy:** 1 and 3 iterations are still lost. 10 iterations recover the y push (3 rejections) at a P99 of 46.5 ms, above the 20 ms period, and are lost in x at t = 1.32 s after a 185 mm excursion.
  - *Why:* warm, it needs 239–265 iterations to produce a publishable plan, because μ ≈ 1e-9 leaves the slacks at the boundary and the fraction-to-boundary steps become 1e-3…1e-6. After `resetDuals()` it still needs 18–31.
  - It rejects 1–3 plans at contact transitions, and its published transition plans carry stance residuals up to 2.1e-3 m/s and cone violations up to 1.3e-2 N.
  - Fixing the warm start would be solver development, which the owner has excluded.
- **O3, transplanted parameters:** unusable on this problem. It is mis-scaled; see amendment 1, item 4.
- **O3, rescaled** (relaxed barrier):
  - the cheapest per tick (P99 5.7 ms quiet);
  - 0 rejections in quiet standing and the step, with 5.6–7.3 mm of CoP margin;
  - **re-seed policy:** lost at both pushes, because its RTI iterate violates the cone by more than 1 N and it needs 4–5 iterations;
  - **keep policy:** RTI-1 full step recovers the x push (3 rejections) but is lost in y; with the line search it is lost in both.
  - It is a reference for a different (relaxed) problem.
- **Parallelization:**
  - *Measured:* evaluation speeds up 3.13× on 4 threads.
  - *Inferred:* about 1.9× per tick for O1 (HPIPM sequential) and about 2.9× for O2 and O3 (one Riccati sequential).
  - O2's stage-wise structure is the better parallel or GPU target. Its algorithm is not ready.

**Recommendation (Claude's, for the owner to accept or reject):**
- **O1 with full-step RTI-1** as the MPC solver for M7. Keep the adaptive budget as an option, not the default, because its P99 exceeds the 16 ms target already on the laptop.
- **Freeze O2** as experimental and do not develop it further.
- **Keep O3 (rescaled) as a test-only reference.**
- **Next performance lever:** parallel stage evaluation on CPU threads. It helps every option, and evaluation is the largest cost. Do it before any GPU work.
- **Risk to watch:** full steps without globalization have no descent safeguard. The publication gate and the fallback are the protection. Disturbances near the capture limit were not tested on a real plant.

**Owner decision (2026-12-13).** D-021 accepted.
- **O1** (equality projection + HPIPM) with **full-step RTI-1** is the primary MPC solver.
- **O2** is frozen as experimental.
- **O3 (rescaled)** is kept only as a benchmark reference.
- No further numerical-solver development, unless the actual humanoid controller exposes a problem that needs it.

## D-022 Priorities after the solver decision (owner, 2026-12-13)
The solver-selection experiment is complete; there are no further synthetic solver competitions. Priorities, in order:

1. **M2 model validation.** Independent Pinocchio–MuJoCo comparison of:
   - joint and frame mappings;
   - forward kinematics;
   - mass and inertia;
   - CoM;
   - mass matrix;
   - gravity and nonlinear effects;
   - centroidal momentum;
   - contact geometry.

   Discrepancies are documented with physically meaningful tolerances.
2. **M3 MuJoCo runtime.**
   - A direct C++ backend: deterministic headless simulation, optional visualization, actuator-command emulation and hardware-equivalent sensors.
   - Configurable computation and actuation delays. The MPC policy is never assumed to be available instantly.
3. **M4 whole-body controller (primary objective).**
   - A separate CPU torque-level WBC using Pinocchio and a constrained QP.
   - Hard constraints: full rigid-body dynamics, contact acceleration consistency, contact wrench constraints, actuator torque limits and joint viability.
   - HPIPM dense vs ProxQP on the actual WBC.
   - Ground-truth state and independent references first. Demonstrations:
     - double-support standing;
     - squat;
     - weight shift;
     - arm motion while standing;
     - single-leg balance;
     - disturbance recovery.
4. **M7 MPC + WBC.**
   - O1 full-step RTI-1 on the 23-joint centroidal formulation, with MPC at 50 Hz and WBC at 500 Hz run asynchronously.
   - Validate MPC predictions against the MuJoCo plant.
   - Measure contact forces, foot slip, torques, tracking, WBC feasibility, policy age and stability.
   - Centroidal-model success is not evidence of rigid-body performance.
5. **Initialization and failure handling.**
   - A reliable, certified startup (investigate the cold-start plateau only as far as needed).
   - Bounded recovery iterations or globalization kept as options.
   - Validation of the full nonlinear trajectory.
   - Explicit handling of stale policies, missed deadlines, mode changes and solver failures. No indefinite reuse of the previous input.
6. **Parallelization.**
   - Persistent worker threads for stage-wise work: evaluation first, then projection.
   - Benchmark the full MPC with 1, 2 and 4 workers, plus WBC timing under concurrency.
   - Remove avoidable allocations in `CentroidalOcp::evaluate`.
   - Must not delay the first MuJoCo MPC–WBC demonstration.
7. **GPU** deferred until an integrated MuJoCo controller and end-to-end profiling exist. The CPU implementation is the reference.
8. **Validation.**
   - The μ = 0.4 sensitivity run.
   - Model mismatch, contact transitions and disturbances on the full rigid-body simulation.
   - Measured results kept separate from inferred ones.
9. **Next deliverable.** A MuJoCo video or live demonstration of G1 standing, squatting, weight shifting and balancing with our WBC; then MPC integration.

## D-023 Repository layout and naming (owner, 2026-12-13)
**Decision.** Module naming follows legged_control (Qiayuan Liao), using the `humanoid_` prefix, inside one standalone CMake project. Not reproduced: the ROS package structure, catkin, and legged_control's unneeded abstractions. Layout and module list: PLAN.md §11 and ARCHITECTURE.md.
- Each module is `humanoid_<name>/{include/humanoid_<name>/, src/, CMakeLists.txt}` with one library target of the same name.
- The C++ namespace stays `hc`, with sub-namespaces unchanged, so `hc::mpc::CentroidalOcp` now lives in `humanoid_interface`.
- Modules are created only when they contain functionality.

**The refactoring is structural only.** No formulation, algorithm, tolerance or controller behavior changed. Verification:
- the same 17 test executables and 80 tests pass;
- dev and release presets build without warnings;
- every benchmark builds.

**Path and target mapping** (older entries in this file, BENCHMARKS.md and `benchmark_logs/` use the old names):

| old | new |
|---|---|
| `src/ocp/*.hpp`, `src/qp/*.hpp` | `humanoid_optimization/include/humanoid_optimization/{ocp,qp}/` |
| `src/ocp/*.cpp`, `src/qp/*.cpp` | `humanoid_optimization/src/{ocp,qp}/` |
| `src/model/` | `humanoid_model/{include/humanoid_model,src}/` |
| `src/contact/` | `humanoid_contact/{include/humanoid_contact,src}/` |
| `src/mpc/centroidal_ocp.*` | `humanoid_interface/{include/humanoid_interface,src}/` |
| `robots/g1_23dof/` | `humanoid_examples/humanoid_g1/description/` |
| `tests/{ocp,model,contact,mpc}/` | `tests/{humanoid_optimization,humanoid_model,humanoid_contact,humanoid_interface}/` |
| targets `hc_ocp`, `hc_qp_hpipm`, `hc_sqp` | `humanoid_optimization` (one library; the old sub-libraries existed only for internal dependency hygiene) |
| `hc_nlp_ipm` | `humanoid_optimization_nlp_ipm` (kept separate: experimental, frozen) |
| `hc_model`, `hc_contact`, `hc_mpc` | `humanoid_model`, `humanoid_contact`, `humanoid_interface` |
| `hc_warnings`, `hc_test_support`, `hc_add_test` | `humanoid_warnings`, `humanoid_test_support`, `humanoid_add_test` |
| `HC_ROBOTS_DIR` + `/g1_23dof/` | `HC_G1_DESCRIPTION_DIR` |

**Consequence.** `humanoid_interface` now links HPIPM transitively, through `humanoid_optimization`. Before, `hc_mpc` linked only the HPIPM-free `hc_ocp`. Its sources still include only `ocp/nonlinear_ocp.hpp` from the solver module.

## D-024 M2 model agreement: accepted discrepancies and plant facts (2026-12-13)
**Evidence.** `tests/humanoid_mujoco/test_model_agreement.cpp`; BENCHMARKS.md "M2"; `benchmark_logs/m2_model_agreement.txt`.

The URDF (Pinocchio, authoritative) and the MJCF (MuJoCo plant) agree within tolerances set from the MJCF's printed precision. Agreement covers mapping, FK, inertia, CoM, M, b, gravity, momentum, torques, forward dynamics and IMU and contact frames.

**Accepted, explained discrepancies**
1. **1 g mass assignment.** The MJCF puts the 1 g `pelvis_contour_link` on `torso_link`; Pinocchio keeps it on the pelvis.
   - The effect is below every physical tolerance we use: whole-body CoM 2.6e-7 m.
   - The test pins it.
   - **Not corrected:** both files stay byte-identical to upstream.
2. **Joint ranges** in the MJCF are rounded to 4–5 decimals (≤ 2.1e-6 rad).
3. **The MJCF has no joint velocity limits.** The URDF limits are used by the controllers. The plant does not enforce them, as on the real robot, where they are a controller responsibility.

**Plant facts** (MJCF defaults, not overridden yet; M3 sets plant options explicitly through `mjSpec` and logs them):
- 2 ms Euler step, pyramidal cone, condim 3.
- Sliding friction **μ = 1.0** on feet and floor. The MPC assumes 0.6 and the WBC will assume ≤ 0.6, which is conservative relative to the plant. A sensitivity run with plant μ = 0.4 belongs to the D-022 validation.
- No armature, no damping.

## D-025 Joint armature: assumed 0.01 kg m² on every G1 joint (2026-12-13)
**Problem.** The URDF and the upstream MJCF have no armature (reflected rotor inertia). A plant without armature is also *numerically* unsuitable for an explicitly evaluated motor PD.
- The light distal joints have link inertia of order 1e-4 kg m², so kd Δt / I ≫ 2.
- *Measured:* with kp 300 and kd 5, PD standing falls at Δt = 0.5 ms and sits in a torque limit cycle at 1 ms.
- *With 0.01 kg m²:* stable at 0.5, 1 and 2 ms, with smooth torques (max 8.3 N m).

**Decision.**
- **Value:** 0.01 kg m² on every actuated joint, `model::kAssumedG1Armature`. This is the uniform value of the MuJoCo Menagerie G1 model (`unitree_g1/g1.xml`, default class `g1`, which states no derivation) and of unitree_mujoco. **It is an assumption, not identified on hardware.**
- **Single source:** `RobotModel(urdf, armature)` sets Pinocchio's `model.armature`, which CRBA and ABA use. The Simulator copies it into MuJoCo by joint name (`StateMap::copyArmature`), so plant and controllers agree (test: M 2.5e-7, forward dynamics 1.4e-6 relative).
- **Mismatch experiments:** `SimulatorOptions::armature` overrides the plant only.
- **Not adopted:** Menagerie's `frictionloss = 0.3`. It is a separate assumption with no basis yet; plant damping and friction loss are robustness parameters (`joint_damping`).

## D-026 Configuration files: minimal INI-style, no dependency (2026-12-13)
**Decision.** PLAN.md §11 anticipated YAML via yaml-cpp. The owner asked for a simple mechanism without a large framework.
- **Format:** `[section]` and `key = value`, holding numbers, booleans, strings and whitespace-separated vectors, with `#` and `;` comments (`humanoid_common/config.hpp`).
- **Validation:**
  - missing keys throw;
  - malformed values throw;
  - unread keys are reported (`unusedKeys()`), which catches misspellings;
  - `dump()` gives the verbatim configuration for run logs.
- **Location:** robot-specific files live in `humanoid_examples/humanoid_g1/config/`.

**Rejected:** yaml-cpp. It adds a pinned dependency for features (nesting, anchors) that we do not need now. Revisit if nesting becomes necessary.

## D-027 Visualization: optional Python replay with the same MuJoCo version (2026-12-13)
- **Problem:** no GL, GLFW or X11 development headers are installed, and installing them needs sudo. A C++ viewer is therefore not buildable now.
- **Decision:**
  - The C++ plant writes a binary qpos log (`HCQPOS1`).
  - `tools/replay.py` renders videos and single frames offscreen (EGL; OSMesa as the fallback), or opens MuJoCo's passive viewer.
  - It uses the PyPI wheel `mujoco==3.17.0`, the same engine version, in the **optional** uv dependency group `viz` (`uv sync --group viz`). That group is locked for x86_64 and aarch64, and the default sync does not install it.
- **Unaffected:** controllers and the simulator never need Python (PLAN §1).
- **Later option:** a live C++ viewer, if the GL development packages are installed with the owner's approval.

## D-028 MuJoCo runtime design (M3, 2026-12-13)
- **Physics step:** 1 ms by default. The motor law τ = clamp(τ_ff + kp (q_des − q) + kd (q̇_des − q̇), ±effort) is evaluated *every physics step* with the true joint state, like a motor driver with its own encoders. Commands arrive at the controller rate.
- **Sampling:** `mj_step1`/`mj_step2` split. The observation is sampled at the start of a step (kinematics, gyro, encoders), and the accelerometer at the same instant with that step's torque. The newest observation is therefore one physics step old; delays add to this.
- **Delays:** command and observation delays are fixed-capacity delay lines in simulation time. Lockstep is deterministic: identical seeds give bitwise-identical logs and observations (tested).
- **Ground truth** is a separate accessor (Pinocchio q, v; per-foot contact wrench about the sole point), never part of `RobotObservation`. Its contact-force sign and magnitude are tested: the time-averaged normal force equals m g.
- **Plant overrides** (armature, damping, friction, timestep, integrator) are applied to the compiled model and printed by `describe()`. The MJCF stays byte-identical.
- **Interfaces:** `MujocoRobotIO` implements `common::RobotIO`, so controllers see only the canonical types.

## D-029 Owner brief for autonomous development (2026-12-13)
**Recorded.** The owner's brief of 2026-12-13 governs this session.
- **Fixed decisions:** D-021 (O1 full-step RTI-1), 23-joint MPC, the MPC–WBC split, and a **hierarchical weighted WBC**.
- **Immediate deliverable:** a G1 walking in MuJoCo with our centroidal MPC and WBC.
- **Autonomy:** milestones are validated, documented, committed and pushed without waiting for approval.
- **Hardware:** no hardware contact.

**WBC requirement.**
- Two modes over the same task definitions:
  - single-level weighted;
  - strict lexicographic hierarchy, with weighted compromises within a level and exact preservation of higher levels, never emulated by large weights.
- Hard physical constraints at every level: dynamics, torque limits, contact wrench cone, zero inactive wrench, joint viability.
- Contact consistency is hard when rigid contact is required. Its loss is reported and recovered, never silently relaxed.
- The solver is chosen between ProxQP and HPIPM dense by measurement. No new QP solver.

This supersedes PLAN §6.7's "single weighted QP; HQP only if a requirement appears", which is now updated.

**Milestone numbering of the brief** (used in PROGRESS from here on):
- M3 runtime; M4 WBC; M5 estimation; M6/M7 centroidal MPC; M8 asynchronous integration; M9 locomotion; M10 GPU; M11 robustness.
- PLAN §15 numbers robustness M10 and SDK2 M11/M12. The hardware milestones keep PLAN's numbers and **remain pending**.

**Git.** Ordinary commits and pushes to `origin/main` are authorized for this session, with no attribution trailer.

## D-030 WBC design decisions and findings (M4, 2026-12-13)
**No force sensing (hardware constraint, restated by the owner).** The G1 has no foot force or torque sensors.
- No controller input may come from contact forces.
- Touchdown is detected kinematically: the swing sole within 1.5 mm of the stance sole's height for 2 ticks.
- The foot wrenches in the WBC are its decision variables λ, i.e. planned values, not measurements.
- MuJoCo contact forces (`GroundTruth::foot_wrench`) are evaluation telemetry only. They are never fed back.
- The estimator (M5) must work from encoders, IMU and kinematics, with joint-torque residuals possible later.
- The WBC demos currently run on ground-truth q and v, and every output labels that state as GROUND TRUTH.

**Backend and regularization**
- **HPIPM dense is the default.** ProxQP as the level-QP backend fails on degenerate reduced QPs: random lexicographic problems 2 of 40, and the G1 single-support cases with active friction rows. As an independent reference it failed to converge on 32–37 of 40 cascades at 1e-8..1e-10.
- **Regularization acts only on each level's free directions** (H = XᵀX + ε Z Zᵀ, Z = null(X)).
- **ε = 1e-7 in the scaled variables.** At 1e-10 and 1e-8, HPIPM stalls on single-support friction cases. When inequalities couple a task to its free directions, the level optimum is biased by O(ε): 4e-4 m/s² on a 2 m/s² CoP-limited CoM acceleration at 1e-7. Preservation of each level's achieved rows is exact regardless.

**Test tolerance amendments** (changed after observing results; original values kept here):
- *Equilibrium:* |a| ≤ 1e-6 became ≤ 1e-3 rad/s². Level-4 torque minimization trades a little posture acceleration for torque: 9.5e-6 hierarchical, 3.1e-4 weighted. Not a solver error.
- *Ideal-plant foot drift:* ≤ 1e-4 m became ≤ 3e-4 m with contact_kp = 0, plus a new ≤ 1e-5 m case with contact_kp = 100. Velocity-level stabilization leaves the Euler drift of 1.1e-4 m; the position term removes it (1.4e-10 m).
- *Top-level task residuals in the level-change test:* ≤ 1e-6 became ≤ 2e-3 (m/s², rad/s²). This is the ε bias above with the CoP at the heel. Measured 4.8e-6 and 7.1e-4.

**Contact model in the closed loop** (ground truth, MuJoCo plant)
- **Contact position stabilization, final: contact_kp = 100, with the stance anchors re-captured at t = 0.5 s on the settled, loaded feet.**
  - The anchors captured at t = 0 had been 1.7 mm above the settled soles (initial clearance plus sinkage). That bias, not the stabilization itself, caused the static error.
  - An intermediate configuration with contact_kp = 0 made double support exact but stepping fell (25.6 s). With kp 100 and settled anchors, stepping runs 30 s with 0 failures (BENCHMARKS "M4 final"). The advisor's one-change-at-a-time plan found this.
- **Touchdown anchors are footholds on the terrain:** measured x, y and yaw, ground height, sole flat. A measured pose of a lightly loaded foot would hold the foot above the surface.

**Reference generation**
- **Feed-forward:** velocity and acceleration feed-forward on every analytic and interpolated reference. Without it, CoM lag was 1.9–2.2 cm in the squat and shifts; with it, 0.9 and 4.2 mm.
- **LIP-feasible weight shifts:** accelerating the CoM away from above a foot needs the CoP outboard of it, so a ≤ ω² Y. Shift durations are derived from this bound with a 40 % margin, for example 2.5 s foot-to-foot. A 1.5 s shift demanded 0.52 m/s² against about 0.30 available, and the level-1 CoM task was then met with arm-generated angular momentum while the pelvis orientation diverged.

**Corrections and unimplemented items**
- **Angular-momentum damping now sits at level 4 (redundancy).** The claim that "at level 2 it forbade swing-leg motion" is **not supported**: the level change was made in the same edit as the feed-forward, and its effect was not isolated.
- **MATHEMATICS §11's recovery step 2 is not implemented** (a retry with contact consistency demoted to a task). The controller currently reports the failure, reuses the last valid torque for at most 5 ticks (10 ms), then falls back to a joint PD hold, and counts every such tick.
- **Operational baseline: weighted WBC** (`wbc_weighted.conf`).
  - Hierarchical stepping has P99 2.18 ms and max 2.87 ms, missing the 2 ms period.
  - The owner's rule: keep weighted operational and preserve hierarchical.
  - The weighted mode also recovered a forward push that the hierarchical mode did not (BENCHMARKS "M4 final").
- **DOF budgeting of the hierarchy** (corrected configuration).
  - With the CoM alone at level 1, the hierarchy met it with the arms as reaction masses, and they struck the body. This is a property of that configuration (a PD demand beyond the CoP limit at the top level), not of strict priority as such.
  - With 19 level-2 rows, the swing foot at level 3 had 4 of the 6 DOF it needs, and the swing leg folded up to the hip.
  - Final levels: 2 = CoM, orientation, swing foot, arm posture (22 rows within 23 DOF); 3 = angular momentum; 4 = posture and torque.
- **Weighted swing-foot weight 2000.** At 100 the swing foot hovered 4 mm above the ground against the CoM task (weight 1000), so the touchdown was never detected.
- **Pass criteria now include counted touchdowns and zero non-foot plant contacts.** Results without them were invalid (BENCHMARKS "M4 interim").

## D-031 Arm clearance, level-QP mode and failure classification (M4 revision 2, 2026-12-13)
**Arm posture: shoulder roll abducted by 0.2 rad (mirrored), a reference choice.**
- **Finding.** Every non-foot plant contact in the lateral pushes (12–62 ticks, both modes) was `torso_link <-> left_shoulder_yaw_link` (new `Simulator::otherContactPairs`). At shoulder roll 0, the MJCF collision model puts the upper arm **0.05 rad** from the torso. A 14 N·s push made the arm lag by 0.054 rad.
- **Choice.** `standingConfiguration(hip_pitch, knee, shoulder_roll)` and `simulation.conf [standing] shoulder_roll = 0.2` give 0.25 rad of clearance. The default argument stays 0, so the MPC benchmarks keep their reference.
- **Result:** 0 non-foot contacts in every push and demo that does not fall.

**Level QPs: HPIPM ROBUST mode (`wbc.hpipm_mode = 3`) instead of BALANCE.**
- **Classification.** On every first-level failure, a phase-1 problem over the equality null space now computes t*, the smallest uniform violation of the hard inequalities (MATHEMATICS §11; `LexSettings::classify_failures`).
  - t* ≈ 1e-11 means the hard set is feasible and the failure is numerical.
  - t* > 1e-6 means the hard set is infeasible; the most violated group is reported.
- **Hierarchical step, BALANCE:** 185 failures. The first 60 were numerical: status 1, the 200-iteration cap, at t* ≈ 1e-11. The later cone-infeasible ones came after the robot was already disturbed. The run fell.
  - ε 1e-6 or 1e-5 did not remove the numerical failures.
  - tol 1e-8 reduced them to 10–30.
  - SPEED was worse: 347 failures and a fall.
  - **ROBUST: 0 failures.**
- **Full matrices with ROBUST** (BENCHMARKS "M4 final, revision 2"):
  - 0 failures in all 14 demo runs;
  - weighted: 0 failures in every push. With BALANCE, the 14 and 20 N·s lateral pushes had 6–60. Those failures were never classified, so calling them physically infeasible would have been unsupported. Under ROBUST they disappear.
  - **Cost:** latency up 25–50 %. The worst P99 is 413 µs (hierarchical stepping), against the 2 ms period.

**Hierarchical stepping is fragile (open).** With ROBUST it completes 8 touchdowns with 0 failures, but the pelvis orientation error reaches **0.22 rad** in the double support after a touchdown, when load moves quickly onto the new foot. Weighted reaches 0.010 rad.
- Level-2 weights do not act monotonically: orientation weight 10 gives 0.145 rad, 100 falls, and 100 with CoM and swing at 100 gives 0.050 rad.
- Hierarchical also falls after a 10 N·s backward push with 0 solver failures, so that is a control weakness, not a solver one.
- **Not tuned further.** Weighted stays the operational baseline (D-030), and the hierarchy is preserved. Its stepping defect is recorded for later.

## D-032 MPC–WBC integration: interfaces, lockstep timing, first results (M7, 2026-12-13)
**Interfaces** (`humanoid_planning`, `humanoid_mpc`, `humanoid_controllers/MpcWbcController`)
- **The gait planner owns the contact schedule and the footholds.** Touchdown is an event from kinematic detection, because the G1 has no force sensors.
- **The WBC contact set is the authority.**
  - A lift-off deactivates the foot's contact.
  - An accepted touchdown activates it at the measured foothold, which the next MPC tick also uses.
  - A late touchdown holds the gait clock.
  - Contact-mode mismatches between the policy and the WBC are counted.
- **The policy is indexed by absolute time** (t0, valid_until = t0 + 0.1 s) and sampled without allocation. Sampling outside validity is refused, never extrapolated; the WBC keeps its previous references and counts a stale tick.
  - **q:** manifold interpolation.
  - **Wrenches:** zero-order hold.
  - **CoM acceleration feed-forward:** g + Σf/m, from the planned wrenches.
  - **Angular momentum rate:** Σ (p_i − c) × f_i + τ_i.
- **One publication gate** (`humanoid_mpc/plan_gate`), shared with the solver benchmark. Bench parts C and T reproduce the archived results through it.
- **Conventions checked against Pinocchio's dynamics** (`test_mpc`). MPC wrenches (world axes, about the sole points) and WBC λ (LOCAL_WORLD_ALIGNED sole Jacobians) give the same centroidal momentum rate to 1e-9 relative. h_WBC = m h̄_MPC.

**Lockstep timing.** The MPC is solved inside the 500 Hz loop every dt = 20 ms, from that tick's ground-truth state. Its policy becomes active `mpc.policy_delay` later. Simulated time does not advance during the solve (M8 replaces this with threads).

**Results** (BENCHMARKS "M7")
- **Shadow mode:** 250/250 plans published. Planned Σf_z is within 1.5 % of m·g, and the MPC's left-foot force agrees with the independently solved WBC λ to 2.3 N.
- **Closed-loop standing, weighted WBC:**
  - stable for policy delays of 6, 10, 14 and 20 ms: every plan published, CoM tracking error 0.5 mm, 15 s;
  - **diverges for delays of 0 and 2 ms:** a slowly growing CoM oscillation with a period of about 3 s, then a fall at 8–10 s.
- **Cause of the small-delay instability: not identified.**
  - With delay ≈ 0, every activation re-anchors the WBC references at the measured state, so the WBC's own position feedback on plan-versus-actual errors vanishes.
  - Stronger MPC posture or momentum costs made it worse (σ_joint 0.05 and 0.02, σ_hlin 0.01: falls at 5–10 s).
  - ~~The asynchronous architecture has a delay of at least the solve time (6–9 ms on the laptop), so the operating range is stable.~~ **Overstated, corrected in D-036.** Walking needs at least 10 ms, and activation must be at a fixed delay.
- **Stepping in place with MPC + WBC fails (open).**
  - N = 25, dt = 0.02: falls after the first step.
    - **Hypothesis (not isolated):** the 0.5 s horizon ends at touchdown when the foot lifts off. The advisor's reading is that the reference was physically infeasible instead: with `com_sway = 0` it held the CoM at the feet midpoint through single support. See the quasi-static result below.
    - The plan let the CoM accelerate toward the swing side, reaching 0.35 m/s at touchdown. The capture point was 0.14 m, outside the landing foot's 0.12 ± 0.02 m.
    - Then came gate rejections (`stance_residual`, `solver`), stale policies, and the fall.
  - N = 50: survives 12 s and 9 steps, but with 105 rejections, 0.2 m CoM error and arm–torso contacts.
  - dt = 0.03: falls.


**Handling fixes and the quasi-static MPC step** (2026-12-13, follow-up)
- **Stale policy.** The WBC now holds only the position references. CoM velocity and acceleration feed-forward, angular-momentum reference and rate, pelvis angular velocity, joint velocities and wrench tracking are zeroed. Before, a stale 610 N stage's feed-forward kept being applied.
- **Rejected tick.** The *next* tick re-seeds at its own fresh measurement, with `iterations_after_reject` iterations. Before, it re-seeded at the rejected tick's state, so it linearized one period behind and caused cascades of up to 16 rejections.
- **Arms.** The WBC arm task keeps the nominal arm posture, and the MPC gets an arm posture tolerance of σ = 0.02 rad (`mpc.sigma_arm_joint`; new per-joint `CentroidalSettings::sigma_joint_each`). Before, the policy swung the arms into the torso.
- **Discriminating run: a quasi-static step through the MPC path**, with the passing WBC-only timing: `com_sway` 1, double support 2.5 s, swing 0.8 s, unload 0.3 s, N = 25, delay 20 ms, 30 s.
  - 1449/1450 plans published (one `friction` rejection), 0 stale ticks, 0 WBC failures.
  - 8 counted touchdowns, 0 non-foot contacts.
  - Max CoM error 1.5 mm, max pelvis error 0.020 rad, max τ/τ_max 0.47.
  - **So the MPC + WBC pipeline is sound. The earlier failure was the dynamically infeasible reference plus the handling bugs.**
- **Remaining:**
  - 151 contact-mode mismatch ticks at lift-off: stage modes were taken at the node and time was floating-point.
  - Σf_z transients up to 50 % at the transitions.
  - The dynamic gait.

## D-033 Dynamically consistent references for MPC stepping and walking (M9, 2026-12-13)
**Problem (D-032).** With the CoM reference at the feet midpoint, a single support asks the stance sole for a CoP far outside its support: about m·g·0.12 ≈ 38 N·m. The input reference put all of m·g on one foot with a torque that balanced the moment about the CoM. State and input references were inconsistent with any feasible motion. The advisor diagnosed this.

**Decision: a linear-inverted-pendulum (LIP) reference from the footstep schedule.** It is the standard DCM construction (Englsberger et al., 2015). Here it is used as a *reference* for the MPC, which still enforces the full contact model.
- **ZMP reference:**
  - In single support it is at the stance foot, plus the standing CoM offset along the foot's heading (the standing ZMP is under the CoM).
  - In double support it moves linearly between the supports.
  - The plan ends standing after `preview_steps` = 4 steps. The truncation error decays as exp(−ω·Δt).
- **DCM:** ξ = c + ċ/ω, with ω = √(g/z_c). It is the bounded backward solution segment by segment: ξ = p + b/ω + K·exp(ω(τ − τ_b)).
- **CoM:** the stable forward solution from the reference's own anchor, c = p + (K/2)·exp(ω(τ − τ_b)) + C·exp(−ω(τ − τ_a)). It is closed-form, so `sample()` stays pure and allocation-free. The anchor is re-set at every `update()` on the current plan, so the reference is continuous in time; its velocity changes when an accepted touchdown changes the plan.
- **Input reference:** F = m(c̈_ref − g) acting through the ZMP reference (`CentroidalOcp::referenceInput(x, left, right, com_acc, zmp)`).
  - Single support: F on the stance foot, with the torque that puts its CoP at the ZMP.
  - Double support: F split by the ZMP's position along the feet.
- **Lift-off force ramp: a hard input bound.** A stance foot's f_z ≤ m·g·(time to lift-off)/`unload_time` (`setNormalForceLimit`). This matches the WBC unload task, where the plan previously had 500 N on a foot that the WBC was unloading.
- **Stage contact modes from the stage midpoint**, and integer tick time in the app. Mismatches fell from about 9 to about 3 ticks per transition; the remainder is the 20 ms policy delay across event times.
- **Tests:** c̈ = ω²(c − p) to 1e-9, velocity and acceleration against central differences, ZMP at the stance foot in single support, continuity across updates and touchdowns, bounded, back over the feet after a stop.

**Results** (BENCHMARKS "M9"). Ground truth, lockstep, policy delay 20 ms, 0.5 s swing and 0.6 s double support.
- **Every run:** 0 WBC failures, 0 stale-policy ticks, 0 non-foot contacts. CoM error ≤ 2.5 mm, pelvis error ≤ 0.025 rad.
- **Dynamic stepping in place:** 17 steps in 20 s.
- **Walking:**
  - forward 0.1 m/s: 1.78 m in 20 s;
  - forward 0.2 m/s commanded: stride-limited by `max_step` 0.15 m per 1.1 s cycle, so 2.42 m;
  - backward −0.05 m/s: −0.89 m;
  - lateral 0.05 m/s: 0.84 m;
  - stop on command: the step in progress finishes, then the robot comes to rest.
- **Turning (corrected follow-up).** The first runs reached only about 75 % of the commanded heading (2.80 against about 3.6 rad).
  - **Measured cause:** every landed foot was 0.055 rad short of its planned yaw (0.165 of the 0.22 rad step increment), because the WBC swing-orientation task had a moving yaw reference but zero angular-velocity feed-forward. The measured foothold seeds the next step, so the shortfall compounded.
  - **Fix:** the planner now provides the swing yaw rate and acceleration (FD-tested), and the controller feeds them forward. Landed yaw now matches the plan to 0.001 rad.
  - **Result:** turning 0.2 rad/s gives 3.656 rad in 20 s (expected ≈ 3.66), and the arc gives 2.74 rad (expected ≈ 2.75).
- **Not shown:** walking on the estimated state (M5), asynchronous execution (M8), and speeds or terrains beyond these.

## D-034 State estimation baseline: contact-aided linear KF (M5, 2026-12-13)
**Decision.** Implement the PLAN §6.8 "initial estimator" (MATHEMATICS §12; `humanoid_estimation::KinematicKf`).
- **State:** base position and velocity plus both foot positions, all in W.
- **Orientation and body rate** come directly from the pelvis IMU, rotated by its mounting (the URDF frame `imu_in_pelvis`).
- **Prediction:** the accelerometer specific force, with ω × (ω × r_imu) compensated.
- **Stance-foot measurements:** kinematic position, zero foot velocity, flat-ground height.
- **Contact:** the controller's contact set. There is no force sensing.
- Fixed-capacity matrices, Cholesky-solved gain, Joseph update.
- **Ground truth** is used only for initialization (base position and velocity) and for evaluation.

**Why this and not the invariant EKF first.** PLAN requires the KF's limitations to be measured before anything else is added. They have not shown up in these scenarios: drift ≤ 3.4 mm and velocity RMS ≤ 12 mm/s, even with sensor noise.

**Assumptions, stated**
- **Flat ground:** the height measurement assumes ground height 0.
- **Contact:** binary.
- **ω̇ × r_imu neglected.**
- **Sensor noise values for the sensitivity runs:**
  - gyro 5e-4 rad/s and accelerometer 1e-2 m/s² are the *MJCF sensor metadata* (Unitree model files), not hardware measurements;
  - encoder 1e-4 rad, 1e-2 rad/s and orientation 1e-3 rad are *test values*.
- **Filter noise settings** (`KfSettings`) are engineering choices, not identified.

**Results** (BENCHMARKS "M5")
- **Conventions:**
  - orientation agrees with ground truth to 9e-7 rad and gyro to 1e-5 rad/s (no noise);
  - 0.5 s of IMU-only integration at rest drifts 9e-5 m/s, which confirms the specific-force *sign* and the gravity convention (`test_kinematic_kf`). At rest ω ≈ 0, so this does **not** test the offset term or the frame (narrowed after review).
  - **Frame evidence:** the KF runs while turning up to 3.7 rad of yaw, with world-velocity RMS of 10–12 mm/s. A frame error would scale with the rotation.
  - **Offset term:** ω²·r_imu ≈ 0.004 m/s² in these runs. It is not separately verified.
- **Simulated IMU orientation:** true orientation plus white noise (no bias, no drift, no magnetometer model). The drift numbers below are bounded by that idealization; a real IMU's yaw drift would add to them.
- **All 7 WBC demonstrations in both modes on the estimate, with no ground truth in the loop:** 0 failures and 0 non-foot contacts. Weighted results match ground truth within a millimetre (CoM error 0.6–7.9 mm).
- **Hierarchical:**
  - stand has a τ/τ_max = 0.49 transient in the first 24 ms. Velocity error during the initial 1 mm drop is up to 0.26 m/s.
  - stepping keeps its known pelvis excursion (0.30 rad), with xy drift 3.4 cm.
- **MPC + WBC stepping and walking on the estimate, with and without sensor noise:** the same steps and distances as on ground truth, 0 WBC failures (BENCHMARKS "M5").

## D-035 Safety supervisor (PLAN §9, 2026-12-13)
**Decision.** `humanoid_safety::SafetySupervisor` is the last stage before the motors (MATHEMATICS §13). It depends only on common types and the joint limits, not on the MPC, the WBC solver or the GPU. It is allocation-free.

**Checks** (each tick):
- sensor validity (finite values, unit IMU quaternion);
- observation age (watchdog, 10 ms);
- controller state validity;
- base tilt (0.6 rad);
- measured joint positions (URDF limit + 0.05 rad margin) and velocities (1.2 × v_max);
- consecutive controller failures (**5, i.e. 10 ms**, equal to the controllers' torque-reuse bound; first set to 25) and stale-policy ticks (50, i.e. 100 ms);
- motor-command validity;
- the total motor torque τ_ff + PD (clamped to the effort limit);
- the feed-forward torque rate.

**Modes.**
- **Nominal / Degraded:** per tick and recoverable; clamps and non-critical faults are counted.
- **Fallback:** joint hold around the posture at the transition. **Only from double support.**
- **Damping:** kp = 0, kd = 5. Used for invalid or stale sensors, invalid state, tilt, and hold-type faults in single support.
- Escalation is latched until an explicit `reset()`.
- **No fallback is claimed safe.**
  - Damping during walking ends in a fall in simulation (NaN injected at 5 s: damping at 5.000 s, fall at 5.7 s). It is an emergency stop, not a balance controller.
  - None of these transitions has been validated on hardware.

**Torque-rate limit: 5e4 N·m/s.** This is not a hardware value: it is 2× the largest rate measured in nominal MPC walking (2.5e4 N·m/s; about 50 N·m per tick at touchdown and lift-off). An initial 2e3 N·m/s would have altered nominal control. A hardware-justified value is an open item.

**Layering (follow-up).**
- With a supervisor in the loop, the controllers do not run their own joint PD hold (`own_fallback = false`). They reuse their last valid torque and report the failure, and the supervisor decides: joint hold in double support, damping otherwise.
- A late-touchdown timeout stops stepping. The planner keeps lowering the foot until touchdown, then stands. **This path has never been exercised closed loop.**

**Closed-loop fallback validation.**
- **Standing:** a controller failure injected at 1.5 s leads to joint hold 10 ms later, and the robot is still standing 2.5 s later (`SafetyClosedLoop` test; WBC-only and MPC standing both).
- **Worker stall (realtime):** 0.3 s gives stale policies, then joint hold, and the robot stands (`Realtime.WorkerStallGivesStalePolicyAndSupervisorHold`).
- **Walking:** the same controller failure at 5 s gets a joint hold (double support at that instant), then damping at 5.27 s on tilt and joint-limit faults. **The robot falls.** A joint hold chosen in double support does not save a walking robot.

**Results.**
- **Fault injection** (`test_safety_supervisor`): each fault gives the documented transition and command in the tick it occurs.
- **Supervisor in the loop:**
  - all WBC demos and the MPC walking matrix give identical results, staying nominal throughout;
  - **one exception:** hierarchical stepping, 1846 degraded ticks, where a joint goes slightly past its URDF position limit (within the margin) during the known pelvis excursions (D-031).

## D-036 Policy delay: the mechanism, and fixed-delay activation for the realtime scheduler (2026-12-13)
**Sweep on the current code.** Lockstep, ground truth, 15 s each; `mpc.policy_delay` may now be up to 2 MPC periods (pending-policy ring).

| delay [ms] | 0 | 2 | 4 | 6 | 10 | 20 | 30 | 40 |
|---|---|---|---|---|---|---|---|---|
| stand | falls | falls | stands | stands | stands | stands | stands | stands |
| walk 0.1 m/s | falls | falls | falls | falls (9 steps) | 12 steps | 12 steps | 12 steps | 12 steps |

All stable runs published every plan. The CoM error rises slowly with delay: 1.4, 2.3, 2.7 and 2.9 mm at 10, 20, 30 and 40 ms.

**Mechanism.** The advisor's discriminators, run at delay 0 while standing:
- With only the policy's feed-forward used (CoM acceleration, angular momentum rate, wrenches) and the position and velocity references held at standing, it is **stable** (700/700 plans published, CoM error 1 mm).
- With only the policy's position and velocity references, it **falls**.
- So the instability comes from the references, not the feed-forward.
  - With (near-)zero delay, every activation re-anchors the WBC's CoM, pelvis, posture and momentum references at the state just measured. The WBC's own position and velocity feedback on plan-versus-actual errors therefore vanishes.
  - All regulation is then left to one RTI iteration per 20 ms, which is not enough here.
  - With a delay, the references are the plan's *prediction* for the current time, and the WBC corrects the prediction error.

**Decision for the realtime scheduler (M8).** A policy computed from the state at t0 becomes active at **exactly t0 + T** (T = one MPC period, 20 ms), never on arrival. This is the validated lockstep case. A policy that arrives after t0 + T is a counted deadline miss: the previous policy stays active within its validity, and then the stale handling applies.
- Laptop MPC P99 is 8–11 ms (maximum 18.7 ms) against T = 20 ms.
- **The Jetson is unmeasured.** If its solve time exceeds 20 ms, T must grow; 30 and 40 ms were stable here.

**Allocation (PLAN §8; `test_rt_allocation`).**
- **What was measured:** in MPC walking, after warm-up, one 500 Hz tick of the WBC, gait planner (update plus sampling the full horizon), policy sampler, KF and supervisor.
- **Before:** the WBC allocated about 46 times per tick.
  - a per-tick `std::map` of levels;
  - a fresh `WbcOutput` each tick, which discarded every buffer's capacity;
  - scaled-matrix temporaries;
  - `LexInfo` returned by value;
  - QR and product temporaries;
  - one HPIPM backend re-created whenever consecutive levels differed in size;
  - a zero-vector temporary;
  - cone-block product temporaries.
- **After:**
  - per-level workspaces and backends;
  - member buffers;
  - `noalias()` products;
  - a persistent `LexInfo`;
  - `WbcOutput::reason` as a static `const char*`.
  **0 allocations per steady tick in every component.** Contact-mode changes still allocate (129 allocations over 7 mode-change ticks), because they re-size the problem. Pre-sizing everything to maximum capacity is an open item.
- The WBC demo matrix reproduces revision 2 exactly, latency excluded.

## D-037 Push recovery: MPC + WBC does not beat WBC-only standing (M7 criterion not met, 2026-12-13)
**Comparison** (`scripts/mpc_push_comparison.sh`; log `benchmark_logs/m7_push_comparison.txt`). Identical 0.2 s pelvis pushes at t = 2.0 s, standing, no stepping, ground truth. WBC-only (weighted) against MPC + WBC (lockstep, delay 20 ms).

| push | WBC-only | MPC + WBC |
|---|---|---|
| lateral 8 / 14 / 20 N·s | stands; peak 9 / 22 / 63 mm | stands; peak 13 / 25 / 67 mm |
| lateral 30 / 40 N·s | falls | falls |
| forward 10 N·s | stands, 20 mm | stands, 23 mm |
| forward 20 / 30 N·s | falls | falls |
| **backward 10 N·s** | **stands, 44 mm** | **falls** |
| backward 20 / 30 N·s | falls | falls |

**PLAN M7 requires the largest survived impulse to be ≥ 1.5× WBC-only. That is not met.** MPC + WBC is equal or slightly worse, and worse backward.

**REVISION (same day): the diagnosis below was wrong; the cause was found and fixed.**
- **The wrong premise.** The 10 N·s pelvis push does *not* give a −0.3 m/s CoM step. The feet react, and the measured CoM speed was about 0.08–0.12 m/s. The MPC recovers −0.1 m/s on its own plant, so "formulation limit" was unsupported.
- **What the published plans actually did** (planned CoP per foot logged): the CoP sat at the heel limit of the MPC's support rectangle (x = −0.0723 m, the 85 % margin), but the planned horizontal force stayed small (friction use ≤ 0.1). The plans absorbed the push mostly as **angular momentum** (a heel CoP under vertical load pitches the body) instead of decelerating the CoM. The WBC, which also holds the pelvis orientation, realized only about 0.1 m/s² of deceleration.
- **Fix:** `mpc.sigma_hang` 0.05 → **0.005** m/s, a 10× tighter angular-momentum cost.
  - The backward 10 N·s push is then survived with every plan published.
  - SQP iterations 3 alone, or σ_hang 0.01, did not help.
  - Walking, stepping, turning and standing still work; 0.2 m/s walking now has 6 rejected plans out of 950.
- **Comparison after the fix** (log regenerated): MPC + WBC survives **exactly the same pushes as WBC-only**: lateral ≤ 20 N·s, forward and backward 10 N·s. Both fall at 20–30 N·s. Peaks are a few mm larger with MPC. **The M7 criterion (≥ 1.5× WBC-only) is still not met.** Recovery stepping is the remaining candidate.

**Superseded diagnosis of the backward case** (kept for the record)
- **In MuJoCo:** after the push, the WBC tracks the published MPC plans to 0.1 mm. But those plans let the CoM drift backward at a constant 0.073 m/s, with no deceleration, until the QPs fail (rejections), the policy goes stale, and the robot falls.
- **On the MPC's own centroidal plant** (bench part B): a backward CoM impulse of −0.1 m/s is recovered. At −0.3 m/s (≈ 10 N·s / 32 kg) the run is lost **even with converged SQP**, by QP failures with the CoP at the heel edge and stance feet unloading. The forward +0.3 m/s case was recoverable (BENCHMARKS, G1 standing comparison).
- **So the MPC formulation is the limit, not the integration.** Its hard contact model (μ/√2 pyramid, 85 % sole margins, no stepping) leaves a smaller backward recovery envelope than the reactive WBC achieves on this plant (μ = 1). The WBC-only controller does not plan, so it never faces an infeasible plan.

**Not done; candidates, to evaluate before claiming M7 push recovery**
1. Recovery footsteps (capture stepping) in the planner. This is where a predictive controller should beat a reactive one.
2. The elastic recovery mode the solver already has (D-020: O1 RTI-1 + elastic recovery survived the earlier kick), so that an infeasible tick still yields a classified, relaxed plan.
3. On stale or rejected policies, fall back to the WBC-only standing references, which recover these pushes, instead of holding the last plan's positions.

## D-038 Realtime scheduler: MPC worker thread and triple-buffer handoffs (M8, 2026-12-13)
**Design.** One controller code path with two schedulers (`MpcWbcController::setScheduler`).
- **Lockstep:** the MPC is solved inline, and its policy becomes available `policy_delay` later in simulated time. Deterministic.
- **Realtime:**
  - **MPC worker thread:** owns `CentroidalMpc` exclusively.
  - **RT thread:** at each MPC time it writes the input (t, q, v, a copy of the gait planner) into a lock-free triple buffer. Every tick it takes the worker's latest output from a second triple buffer.
  - **Activation:** a published policy becomes active at **t0 + policy_delay** (20 ms; D-036), or on arrival if later, which is counted as a deadline miss. An input overwritten before the worker took it is counted as dropped.
  - **The RT thread never blocks or allocates for the handoff.** The worker polls every 100 µs; it may wait, the RT thread never does.
- **Triple buffer** (`humanoid_common/triple_buffer.hpp`): three preallocated slots and one atomic index with a fresh bit (acq_rel exchange). Each slot has one owner at a time, so the Eigen payloads need no seqlock.
- **Planner copy:** a value copy of the planner without allocation (fixed-size members only).
- **Pacing (app):** `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` at 2 ms. No RT priority, affinity, CPU isolation or governor change; none was approved.

**Verification**
- **Allocations (follow-up, `test_rt_allocation`).** The malloc counter now counts per thread.
  - In realtime mode the RT thread's controller tick, including the 296 handoff ticks, made **0 allocations** over 1493 measured ticks.
  - **Contact-mode changes still allocate** in the RT thread (WBC re-sizing: 129–262 allocations per run, about two mode changes per step). **The M8 criterion "0 RT allocations" is therefore only partly met.** Per-contact-pattern workspaces are the fix (open).
- **Fault injection on the realtime path:** a worker stall gives stale policies and the supervisor's joint hold, and the robot stands (test).
- **ThreadSanitizer preset (`tsan`):** the triple-buffer two-thread stress test and the realtime closed loop pass.
  - TSan needs `setarch -R` on this kernel (GCC 11 TSan versus high ASLR entropy).
  - MuJoCo's internal compile thread pool, built with its bundled uninstrumented libc++, is suppressed (`tests/tsan.supp`). The plant itself runs only in the RT thread.
- `test_realtime` (RUN_SERIAL, outcome assertions only) covers stand and walk with the worker thread and wall-clock pacing.

**Measured** (laptop, stock kernel; `benchmark_logs/m8_realtime.txt`). Stand, walk, arc and walk-on-KF, 30 s each, all succeed.
- **Tick work** (controller plus plant): median 413–491 µs, P99 1.1–1.4 ms, max 2.4 ms.
- **Wake-up lateness:** P99 ≤ 458 µs.
- **Overruns:** 2–18 of 15 000 ticks.
- **MPC policy arrival age:** median 10–12 ms, P99 12–16 ms, max 30–36 ms.
- **Deadline misses:** 1–2, including the cold start.
- **These are finite-run measurements, not real-time guarantees (PLAN §8).** The Jetson is unmeasured.

## D-039 Review of 94a2b95, findings 1 and 7: WBC regularization bias and output certification (2026-12-13)
An independent review of commit 94a2b95 raised ten findings. This entry covers the two that concern the WBC solver output. Each finding was reproduced before it was fixed.

**Finding 1: regularization bias in the strict hierarchy.**
- **Verified.** The level QP regularizes the free directions Z = null(X). When an active hard inequality couples range(Xᵀ) and Z, the one-shot level optimum is biased, and the hierarchy then preserves the biased value. The previous claims were wrong on two counts:
  - "exact lexicographic optimality" (MATHEMATICS §11, the solver comment) held only without such coupling;
  - "biased by O(ε)" was wrong for the task residual. The cost gap is O(ε), and the residual bias is bounded by √ε‖Zᵀy*‖ (derivation in MATHEMATICS §11, "Regularization bias").
- **Regression tests** (`test_lexicographic`):
  - closed-form cases at the operational ε = 1e-7 reproduce biases of 9.1 % and 0.1 % exactly. The level below cannot repair them;
  - random problems at ε = 1e-7 differ from the independent cascade by 1.1e-4 relative.
- **Measured on the G1** (`benchmark_logs/r1_wbc_regularization_bias.txt`; refined to convergence gives the bias).
  - **Weighted WBC (operational): no regularization and no bias.** With posture and torque tasks in its single level, Z is empty: 0 coupled ticks in squat, shift, single-leg and step.
  - **Hierarchical:**
    - the first non-empty level is coupled on every tick, but the bias is ≤ 3e-9 in stand, arms and squat;
    - shift_y: CoM acceleration 1.4e-4 m/s², pelvis 7e-5 rad/s²;
    - single-leg: CoM 2.3e-3 m/s², pelvis 3.1e-3 rad/s², unload wrench 5.7e-3 N;
    - stepping: CoM 6.5e-3 m/s², pelvis 1.2e-2 rad/s², unload wrench 0.40 N, arms 7e-4 rad/s².
- **Correction implemented: proximal-point refinement** (`LexSettings::refine_max_iter`, `refine_tol`).
  - The level is re-solved with the regularization re-centred at the iterate: the proximal-point method on the level's value function over Z, which converges to an exact optimum.
  - It stops when the regularization's share of the stationarity is at or below the QP tolerance, or when a step fails to halve it (the QP noise floor of about tol/ε along Z).
  - Uncoupled levels are never re-solved (test).
  - Tests: the 9 % bias goes to ≤ 5e-6 in 3–6 steps; random problems to 3.5e-7.
- **Default: off for the G1 (`wbc.refine_max_iter = 0`).**
  - *Insignificant for control.* The measured biases are ≤ 0.6 % of typical CoM feedback accelerations (about 1 m/s²) and far below the tracking errors of the same runs (3.3 cm CoM in hierarchical stepping).
  - *Cost.* A cap of 2 raises WBC P99 from 337 to 594 µs (single-leg) and from 401 to 749 µs (stepping), sequential runs.
  - *Closed-loop effect at cap 1 or 2.* No fall. Single-leg max CoM error is 8.4 mm at cap 1 and 1.0 mm at cap 2, against 1.0 mm one-shot. Stepping is 3.41 and 3.38 cm, against 3.25 cm.
  - *Refining to convergence (cap 50):* the hierarchical stepping demo **fell at 27.2 s**, deterministically. This demo is already marginal (pelvis error 0.22 rad in the one-shot baseline, above 0.2 rad from 8.2 s in this run), and the fall was not investigated further.
  - Recorded as observed, not explained. The refinement remains available for experiments that need exact lexicographic optimality (ORUMAI hierarchies), where its cost must be budgeted.

**Finding 7: certification of the WBC output.**
- **Reproduced.** A level-QP backend that reports success with a NaN solution was certified `ok = 1` in both modes. In the old checks, `x > tol` is false for NaN, and `max(0, NaN)` is 0. The test fails on the old logic and passes now.
- **Fixed.** `verify()` now also requires:
  - finite a, τ and wrenches, plus explicit finiteness of every residual vector (Eigen's max-reductions do not reliably propagate NaN);
  - joint viability: the acceleration bounds imposed this tick;
  - every comparison written as "not within tolerance".

  A backend that reports success at an infeasible point is refused too ("cone violation"; test). The level backends can be injected through a factory (`WbcSettings::backend_factory`), for fault injection only.
- **Viability conflicts.** Outside the viable set, the velocity and capability bounds stay hard, but acceleration toward the violated limit is forbidden; any braking acceleration is allowed (justification: MATHEMATICS §11). Before, the whole velocity interval was kept, so the joint could accelerate toward the limit. An empty velocity interval (|v| > v_max + a_max Δ) brakes at full capability.
  - Test: a knee 1 mrad from its limit, moving toward it at 2 rad/s, with a 50 rad/s² capability and a posture task pulling it further, gets a ∈ [−50, 0] (−16 and −19 rad/s²), is certified, and is reported.
- **Reported to the safety supervisor.** `ControllerHealth::viability_conflicts` makes the tick Degraded; more than `max_viability_conflict` = 25 consecutive ticks (the 0.05 s viability horizon) is a hold-type fault (`kViabilityConflict`; test).

**D-039 addendum (tension flagged in review).** D-039 calls the hierarchical bias insignificant for control, yet removing it changes the closed loop: CoM error 1.0 → 8.4 mm in single-leg at cap 1 (at dcebce9; 9.3 mm with the D-045 code, whose zero rows change the summation order), and the stepping demo fell when refined to convergence. Measured with the D-045 code (`g1_sim --controller wbc`, `wbc.conf`, `--set wbc.refine_max_iter=0/1/2`; single-leg 14 s, stepping 30 s; t > 0.5 s, Damping/fallback ticks excluded): tick-to-tick feed-forward torque rate, refinement off / cap 1 / cap 2, RMS (max):

| demo | off | cap 1 | cap 2 |
|---|---|---|---|
| single-leg (N·m/s) | 378 (4.9e4) | 493 (4.1e4) | 409 (5.0e4) |
| stepping (N·m/s) | 790 (4.4e4) | 891 (4.3e4) | 893 (5.0e4) |

5.0e4 is the supervisor's rate limit, which was hit at cap 2. *Interpretation (a hypothesis, not proven):* the regularization acts as a minimum-norm smoother on the free directions. An exact level optimum is non-unique along them, and removing the regularization lets the solution move further there from tick to tick: 8–30 % more torque jitter. That, not the bias size, is what the closed loop reacts to. Refinement stays off; an exact hierarchy would need its own smoothing (e.g. regularizing toward the previous tick's solution), which is not implemented.

## D-040 Review of 94a2b95, findings 3 and 6: validation order and estimator robustness (2026-12-13)
**Finding 3: validation before estimation and control.**
- **Reproduced** on the 94a2b95 binary (`g1_mpc_sim --gait walk --vx 0.1 --estimator kf --inject-nan 3.0`). The NaN joint velocity went into the KF, whose state became permanently NaN (velocity RMS `nan`), then into the MPC (32 rejected solves) and the WBC (316 failures) before the supervisor saw it and latched Damping.
- **Fixed: three checkpoints per tick** (MATHEMATICS §13). `SafetySupervisor::checkObservation` runs before the estimator; `checkState` runs before Pinocchio, the planner, the MPC and the WBC; `apply()` repeats both and checks the command.
  - Added checks: sizes, the `valid` flag, time stamps (age, future, out of order), unit quaternions (IMU 1e-3, base 1e-6), and PD gains in [0, kp_max] × [0, kd_max]. These are software sanity bounds of 500 N·m/rad and 20 N·m·s/rad, **not hardware values**.
  - The order is implemented once, in `controllers::ControlLoop`, which both simulation apps and the tests use.
  - The controllers (`common::stateUsable`) and the MPC refuse an unusable state themselves (defense in depth). Without a supervisor, the controller's refusal is a bounded failure.
- **Reaction unchanged (D-035):** an invalid observation or state is an emergency (Damping, latched).
  - *Alternative not taken:* treating a single invalid packet like a missing one, holding the last command until the 10 ms watchdog. That is more tolerant of glitches on hardware, but it is a change to the safety policy and is left to the owner.
- **Tests:**
  - supervisor checkpoints (sizes, NaN, quaternions, stale, future and out-of-order stamps, invalid flag, state age, invalid gains and command sizes);
  - closed loop through `ControlLoop`: a NaN observation reaches neither the KF (accepted and rejected counts unchanged) nor the controller, and gives Damping;
  - an observation gap invalidates the estimate, so no controller runs;
  - the MPC + WBC controller refuses a NaN state and recovers on the next tick.

**Finding 6: estimator.**
- **Verified:**
  - the apps overwrote the estimate's time stamp with ground-truth time (`st.t_ns = gt.t`);
  - dt was the caller's fixed 2 ms;
  - no decomposition check, no finiteness check (one NaN poisoned x and P permanently), no gating, and `valid` always true;
  - contact as 0/1.
- **Fixed (MATHEMATICS §12 "Robustness"):**
  - dt from the observations' stamps; the state's stamp is its last accepted observation's;
  - invalid, repeated or out-of-order observations are refused, and a gap over 20 ms makes the estimate invalid until reset;
  - every Cholesky factorization is checked;
  - rollback on a non-finite result;
  - a per-foot χ²₇(0.999) innovation gate, without latching;
  - contact confidence from the controller: touchdown ramp of 20 ms, unload window, measurement noise scaled by 1/c;
  - `valid` = initialized, finite, no gap, base-velocity std ≤ 0.5 m/s.
- **Kept:** the linear KF. No experiment here justifies a more complex estimator (PLAN §6.8: the InEKF stays deferred).
- **Tests:**
  - a NaN, repeated or out-of-order observation is refused and the next one is used, with nothing poisoned;
  - 4 ms intervals from the time stamps;
  - a gap invalidates the estimate;
  - a +0.3 rad knee encoder fault on a stance foot: with the gate, 25 ticks are gated and the base error is 0.7 mm; without it, 5.7 mm;
  - an indefinite covariance skips the update;
  - low confidence drops a foot.

## D-041 Review of 94a2b95, finding 2: the MPC publication gate, warm start after rejection, recovery (2026-12-13)
**Verified gaps (94a2b95):**
- The gate judged only the stages the WBC samples first (3 = 0.06 s of a 0.1 s policy).
- No check of finiteness, the initial state or the nonlinear dynamics defects.
- The gate ran only when the solver reported a usable status.
- Every rejection re-seeded the next tick from a constant guess.
- A missing policy froze the WBC references while the planner kept stepping. Reproduced with an injected solver failure from t = 5 s while walking: a 0.3 s outage or longer made the robot fall at 5.94 s; 80 ms was absorbed.

**Gate (MATHEMATICS §14 "Publication gate").** It runs on every plan, whatever the solver's status, and publishes only if the status is usable and every check passes:
- finite plan;
- initial-state consistency, ‖x_0 ⊖ x_init‖ ≤ 1e-6;
- nonlinear defects of every stage;
- physical constraints on every stage the WBC can sample: K = ⌊validity/dt⌋ + 1 = 6, the stance rows included at the plan's own states for k ≥ 1.

**Defect thresholds: physical, not nominal maxima.** Each bounds a rate-equivalent inconsistency of the sampled references, and over the 5 executed transitions it accumulates to at most the MPC's own cost tolerance σ.
- h̄_lin 0.01 m/s;
- h̄_ang 1.0e-3 m²/s (CoP-equivalent 5.1 mm);
- base position 5e-4 m (25 mm/s);
- orientation 1e-3 rad (50 mrad/s);
- joints 1e-3 rad.

Later stages use 10× these. That is a divergence bound: a tail defect at that bound is brought within the window bound by one more RTI iteration, given the measured quadratic contraction.

**Distributions** (11-run nominal matrix, 10,489 plans; `benchmark_logs/r2_mpc_gate.txt`):

| group | P99 | max |
|---|---|---|
| h̄_lin, joints | round-off (linear dynamics) | ≤ 5e-13 |
| h̄_ang | 3.6e-4 m²/s | 1.2e-3 m²/s |
| position | 8.1e-5 m | 7.9e-4 m |
| orientation | 2.8e-4 rad | 1.6e-3 rad |
| initial state | 2e-15 | 6e-15 |
| gate time | 350 µs | median 260 µs |

- **Worst stages:** 23–24 (the tail), then 0. Within the sampled stages the maxima are 1.0e-3, 1.3e-4 and 3.5e-4.
- **Worst scenarios:** vx 0.2 m/s walking (stride-limited) and the arc.

**Defects diagnosed at their source, not tuned away.**
- They are RTI's single-iteration residuals. Going from 1 to 2 to 3 iterations, the largest h̄_ang defect falls from 1.2e-3 to 5.0e-6 to 3.8e-7 m²/s, and position and orientation behave alike: Newton's quadratic contraction, not a model error.
- They concentrate where the per-tick step is largest: stage 0 (measurement jump) and the newly previewed tail.
- *A hypothesis that failed:* the copied terminal state of the shifted warm start. A dynamics rollout of x_N changed nothing measurable, so it was reverted.
- The formulation and the solver are unchanged (D-021: RTI-1).

**Rejection handling.** The first validation pass re-seeded after every rejection, which produced cascades:
- re-seeded one-iteration plans violated their later stance rows by 2–4 cm/s;
- 7–11 consecutive rejections followed, then stale policies and stopped walks under friction 0.4, a 4 ms delay, CoM ±2 cm, mass −10 %, pushes and stop/start.

Re-seeding is therefore now reserved for unusable iterates (solver failure, non-finite plan, inconsistent initial state). A plan rejected on a physical criterion is the next tick's warm start, shifted by the elapsed time in whole stages (this also prepares finding 5).

**Validation on experiments not used for the thresholds** (28 runs: pushes standing and walking, cadence, step height, lateral, stop/start, turn, mass ±10 %, torso CoM ±2 cm, friction 0.4, armature 0.02, command delay 4 ms, KF with sensor noise, outages at five gait phases):
- **No falls.**
- **Walking, pushes, mismatch:** 0–3 isolated rejections (11 with mass −10 %, 9 of them at the stage-0 stance row, a pre-existing criterion), 0 stale ticks, full walking distance.

**Final nominal matrix with the gate active:**
- 28 of 10,489 plans rejected (0.27 %), all isolated; 0 stale ticks.
- Walking outcomes unchanged: distances within 0.1 mm, CoM error within 0.4 mm.

**Deliberately invalid policies** (`CentroidalMpc::injectPlanFault`, test `TheGateRejectsDeliberatelyInvalidPlans`; also `g1_mpc_sim --inject-plan-fault`). Each is rejected with the expected criterion:
- NaN in the last stage (outside the window);
- x_0 off by 1 cm;
- a 5 mm state jump at stage 3;
- stage-5 friction at twice the cone, detected (friction use > 1.5) beyond the old 3-stage gate;
- a solver failure: the gate still ran and passed the plan; the status alone rejected it.

The next tick publishes again.

**Recovery when policies are missing** (MATHEMATICS §14).
1. Stale policy: the WBC tracks the planner's consistent references.
2. After a grace of policy_delay + one MPC period (40 ms): stop stepping and finish the step in progress. The supervisor sees `recovering` (Degraded), bounded by max_recovery = 2.5 s (finish the step, 0.8 s; come to rest, 1.4 s; plus margin; kRecoveryTimeout beyond).
3. Once the robot is at rest, a still missing policy is stale, and the supervisor's joint hold follows after 100 ms.

Outcomes:
- Outage of 80 ms: walking continues.
- Outage of 0.3 s: the robot stops and stands, then tracks the returning plans.
- Persistent outage at any of five gait phases: the robot stands, then the joint hold takes over.
- Test `PersistentPlanRejectionWhileWalkingEndsInABoundedStandingRecovery`: recovery in 0.73 s, joint hold at 5.96 s, no fall.

A first version declared the recovery complete as soon as the robot was in double support. The joint hold then took over a moving CoM, and the robot fell 2.4 s later. Completion now requires rest (CoM speed < 5 cm/s). **The gait stays stopped until commanded again** (conservative; it does not resume on its own).

**Overhead** (realtime scheduler, MPC worker + concurrent 500 Hz WBC; two 30 s walks each; desktop load average ~4):
- the full gate costs 258–264 µs median and 408–416 µs P99 per MPC tick (about 2.6 % of the 9.8–10.1 ms tick); without the defect evaluation, 120–129 / 196–210 µs;
- MPC tick P99 14.2 vs 13.9 ms;
- WBC P99 1.09–1.12 vs 1.05–1.13 ms;
- policy arrival P99 16 ms in both;
- overruns 5–8 vs 3–5 of 15,000 (noise level).

**Tooling.**
- Plant mismatch options `simulation.mass_scale` (masses and inertias) and `simulation.torso_com_dx/dy` (also for finding 9).
- `gate.*` keys in mpc.conf.
- **Note:** `GateSettings` defaults changed: 6 judged stages instead of 3, plus the physical defect thresholds. `bench_g1_standing` (the closed solver comparison, D-021) uses the defaults, so a rerun would judge more. Its recorded results stand as recorded.

**D-041 follow-ups** (after an independent review of 205beaf):
- **Recovery heading.** `recoveryReferences` composed yaw as Rz(ψ_plan)·R0, which counts the initial yaw twice when the start is yawed (every simulation had started at yaw 0). It now uses Rz(ψ_plan − ψ0)·R0: the planner's absolute heading with the initial pelvis tilt. Test: a 0.6 rad yawed start gives a pelvis error ≤ 0.013 rad during the recovery. With the old composition it would have been about 0.6 rad.
- **The bound exercised.** `kRecoveryTimeout` is tested in two places:
  - supervisor unit test: Fallback in double support, Damping in single support;
  - closed loop: a deliberately short max_recovery of 0.2 s is escalated at 5.32 s, as predicted (5.1 s expiry + 0.04 s grace + 0.2 s).
- **Realtime path** (MPC worker thread):
  - Faults injected through the worker give the lockstep outcomes. A 0.3 s outage ends standing with the supervisor nominal; persistent outages from 5.0 and 5.45 s end in the joint hold at 5.96 and 6.80 s, standing.
  - `Realtime.MpcWorkerThreadStandsAndWalks` now injects two corrupted plans on the worker (rejected; the robot walks on) and asserts that no recovery is triggered.
  - The tsan preset passes with this path.
- **Regression:**
  - Push comparison (standing): every survivable push (lateral 8, 14, 20 N·s; forward and backward 10 N·s) gives the baseline's peak CoM deviations exactly, with 0 rejected plans. The falls at 20–40 N·s are unchanged in outcome.
  - Walk matrix on the KF (10 runs): all stand, same distances, drift ≤ 4.3 mm.
  - KF innovation gate in nominal walking: 0 feet gated (max NIS 2.1; 6.1 with sensor noise; 10.9 in hierarchical single-leg). The gate is not what changed the hierarchical KF single-leg CoM error (1.3 → 6.3 mm, D-040); that cause is not identified.
- **Not isolated noise: the quasi-static stepping run (walk matrix run 2) rejects one plan per step** (8 of 8 steps), each at the first plan after an accepted touchdown (WBC contact set 11, plan 01/10) and each with `stance_residual_plan` at 1.3–1.5 cm/s. The touchdown changes the contact mode of the horizon's first stages under the warm start. This is a contact-transition effect (finding 4): it is diagnosed there, not tuned away here.

## D-042 Review of 94a2b95, finding 5: asynchronous warm starting (2026-12-13)
**Verified (94a2b95).** The runner shifted its guess by exactly one stage after each published solve (`shiftTrajectory`), whatever time had elapsed since the guess's stage 0. With the realtime scheduler the worker solves the latest input, so after skipped requests or a stall the guess was misaligned by (gap − 1) stages: states and contact modes, the latter two stages off at a 3-period gap. Two counting defects:
- `inputs_dropped` double-counted: once in the RT thread while a solve was in progress, and again from gaps in the output sequence. A 30 s run reported 3 drops with 1449 of 1450 outputs.
- After a late tick, `next_mpc_ += period` could fall behind t and issue requests back to back.

**Fixed.**
- **Elapsed-time shift (`205beaf`, D-041).** The iterate refers to its own t0; the next solve shifts it by n = round((t − t0)/dt) whole stages. A guess older than the horizon, or from the future, is re-seeded. `MpcSettings::shift_by_elapsed_time = false` reproduces the old one-stage shift, for comparisons only.
- **Dropped inputs counted exactly.** The worker counts the input sequence numbers it never took (`skipped_inputs`, passed with its output). Outputs overwritten before collection are counted separately (`outputs_lost`). A 30 s realtime walk: 1449 outputs + 1 dropped input = 1450 requests; 0 lost.
- **Request schedule re-anchored to the MPC grid** (start + k·period) after a late tick.

**Tests.**
- `CentroidalMpc.WarmStartIsShiftedByTheElapsedTimeBetweenSolves` (deterministic; stepping plan with a lift-off inside the horizon, the policy itself as the measurement):
  - 3- and 4-period gaps shift by 3 and 4 stages.
  - The aligned warm start gives smaller defects than the old one-stage shift: h̄_ang 5.5e-5 vs 7.8e-5 at 3 periods; at 4 periods 1.8e-4 vs 2.5e-4 m²/s, position 2.7e-5 vs 4.7e-5 m, orientation 5.7e-5 vs 1.5e-4 rad.
  - Modest in stepping in place: little moves per stage.
- `Realtime.WorkerStallsSpanningSeveralPeriodsShiftTheWarmStart` (worker thread, walking):
  - **40 ms stall:** dropped inputs, a 2-stage shift, no stale tick, no recovery, the walk continues.
  - **150 ms stall:** an 8-stage shift (still warm), stale ticks, one bounded recovery, standing.
- **Lockstep runs are unchanged:** every lockstep shift is exactly one stage.

## D-043 Review of 94a2b95, finding 4: contact-mode mismatch (2026-12-13)
**Verified (94a2b95).** Each tick the controller counted mismatches between the policy's stance and the WBC contact set, and continued with the policy's references and feed-forward:
- a wrench target of zero on a foot that had already touched down;
- a CoM acceleration assuming support from a foot still in the air.

Nothing detected the loss of an active contact (`detectTouchdown` skips active contacts).

**Implemented** (MATHEMATICS §14 "Contact-mode mismatch").
- **Bounded adaptation per mismatch type:**
  - A (policy expects a missing contact): drop the CoM-acceleration and angular-momentum-rate feed-forward; bound 0.32 s.
  - B (policy swing, WBC contact): no policy wrench tracked for that foot; bound 60 ms.
  - Beyond its bound, the policy is refused (stale: planner references, then recovery).
- **Kinematic contact-loss detection** in double support: relative sole height > 1.5 cm for two ticks. Deactivate, pull the foot back to its foothold, re-contact at the kinematic touchdown. Reported to the supervisor as a bounded recovery.
- **Fault injection:**
  - `injectTouchdownDelay`: the next acceptable touchdown is accepted late;
  - `injectEarlyTouchdown`: a swing is declared touched down in the air at phase 0.7;
  - app flags `--inject-late-touchdown`, `--inject-early-touchdown`, `--lift-foot` (an upward force on an ankle).
- **`mpc.contact_adaptation = false`** reproduces the pre-review behaviour, for comparisons only.

**Results** (`benchmark_logs/r4_contact_mismatch.txt`; ground truth, supervisor on):

| fault | pre-review | with adaptation |
|---|---|---|
| premature touchdown in the air (walking) | stands, 8 rejected plans | detected as a lost contact (the foot stands higher than the other), re-contacted, walk continues, 2 rejected plans |
| late touchdown 100 ms (walking) | walks on | walks on; adapted, longest mismatch 88 ms, no refusal |
| late touchdown 250 ms | stops and stands | stops and stands (identical: stage-0 stance-row rejections, then recovery) |
| late touchdown 400 ms | planner's late-touchdown timeout, stands | same |
| foot lifted by 180 N for 0.15 s (standing; foot rises ~6 cm) | **falls** (stale → damping) | detected, re-contacted, supervisor nominal, stands |
| foot lifted by 220–250 N (standing; foot rises 10–14 cm) | falls | falls |
| foot lifted by 180 N (walking) | walks on (no loss registered) | walks on (no loss registered) |
| foot lifted by 250 N (walking) | falls | falls |

- **Walking lifts depend on the gait phase (D-046 re-check).**
  - Every row above reproduces with the final code. The walking lifts act on the right foot at t = 4.0 s, in a 10 s run. The one difference: the pre-review 250 N run latches faults 0x18 instead of 0x118; it still falls.
  - **The same 180 N lift at t = 5.0 s, another gait phase:**
    - *with adaptation:* the loss is detected, then Damping (joint limit + controller failure, faults 0x110), and the robot **falls**. Without the supervisor it re-contacts and stops, with no fall.
    - *pre-review:* no loss is registered; the bounded recovery stops the gait, and the robot stands.
    - *with adaptation, lower forces:* 150 N stops; 120 N walks on.
  - In that case adaptation with the supervisor on is worse than the pre-review behaviour. The cause is the same supervisor reaction as in the 220–250 N standing falls, an owner decision.
- **The 220–250 N falls are caused by the supervisor, not the controller.** Without the supervisor, every lift up to 250 N standing is survived (loss detected 40–90 ms after the force starts, re-contact after 0.3–0.4 s). With it, a joint driven beyond its limit by more than the 0.05 rad margin is a hold fault, and without double support that means Damping (D-035). Relaxing that reaction is a safety-policy change and is left to the owner.
- **Nominal walk matrix:**
  - all 11 runs stand; end states within 0.3 mm of D-041;
  - mismatch episodes ≤ 22 ms, 0 refusals, 0 false contact losses.
- **Quasi-static stepping rejects one plan per touchdown (8 of 8; noted in D-041).** Diagnosed: the touchdown makes the planner's clock jump, which changes the contact modes of the horizon's first stages. The warm start's states there still carry the swing foot's descent, and one RTI iteration leaves a stance-row residual of 1.3–1.5 cm/s. With 2 iterations (diagnostic only) there are 0 rejections and the maximum residual is 3.1e-5 m/s. The configuration stays RTI-1 (D-021): the active policy covers the rejected plan (a type-B mismatch, ≤ 22 ms).
- **Tests** (`ContactMismatch.*`): a premature touchdown is detected and re-established; a 100 ms late touchdown is adapted within its bound; a 180 N foot lift is recovered where the pre-review controller fell.

## D-044 Review of 94a2b95, finding 10: DCM recovery stepping (2026-12-13)
**Verified.** The MPC never changed the contact schedule while standing, so standing push recovery was the WBC's ankle and hip strategy with an MPC reference (D-037).

**Implemented** (MATHEMATICS §14 "Recovery stepping"):
- the capturability trigger;
- the capture foothold from the stance-foot ZMP;
- one planner step (`requestRecoveryStep`) with its own swing duration;
- configuration in `[recovery]` (enabled, margin 0.005 m, max_step 0.35 m, min_width 0.12 m, t_swing 0.25 s, lift_delay 0.05 s).

**Measured** (bisection of the largest survived 0.2 s impulse while standing, N·s; `benchmark_logs/r10_recovery_step.txt`):

| push | WBC only | MPC + WBC, no step | MPC + WBC + recovery step |
|---|---|---|---|
| backward | 10.3 | 10.0 | **11.9** |
| forward | 14.1 | 13.1 | 13.1 |
| lateral | 23.1 | 22.7 | 22.5 |

- **The M7 criterion (≥ 1.5× WBC-only) is not met.** The step adds 19 % backward over the no-step MPC and nothing forward or laterally.
- The MPC without stepping is slightly below WBC-only in every direction (1–7 %): D-037 still holds.

**Diagnosis** (what was tried and what failed):
1. *Unperturbed steps work.* With the trigger forced while standing still, the robot takes 6 recovery steps and stands at 0.05/0.25 s (9 steps at 0.1/0.35 s); 0.20 s swings fall.
2. *The first foothold rule was wrong.* Taking the ZMP over the two-foot polygon ignores that lifting a foot moves the only ZMP to the stance foot: the robot fell toward the swing side even unperturbed. Fixed (MATHEMATICS §14).
3. *Lateral pushes load the push-side foot.* When ξ leaves S to the left, the left foot carries the body (318 N vs 0 N). Stepping it out is infeasible, and the unloaded right foot could help only by crossing over, which is excluded. Not implemented: crossover steps, or an earlier, faster weight transfer.
4. *Forward pushes trigger late.* ξ creeps out of S about 0.4 s after the push, when the CoM is at the toes. Unloading one foot then tips the pelvis (0.25 rad) and the touchdown is hard (515 N). Triggering 1–3 cm inside S did not help (sweep: 0 of 12 survived).
5. *The MPC rarely helps during the step.* Re-planning an abrupt schedule change from a disturbed state, one RTI iteration gives plans the gate rejects (defects, stance rows) or QPs that fail. With 2–3 iterations (diagnostic only) they still fail, and so do the falls. The step therefore runs on the planner's references.
6. *A capture-reference variant was worse:* WBC references from the measured CoM state with the LIP feed-forward about the stance foot. It fell even unperturbed (4 steps), so it was removed.

**Kept** because it does not harm:
- no step is ever taken standing undisturbed or after a 6 N·s push (test);
- thresholds unchanged forward and laterally;
- the walking matrix is unaffected (the trigger is active only while standing).

**Next** (not done): crossover or inner-foot steps for lateral pushes; stepping that begins during the push (an external-force or momentum observer, not force sensors); footholds and step timing as MPC decision variables, so the schedule change is solved rather than imposed.

**Tests:**
- `GaitPlanner.RecoveryStepIsOneStepToTheRequestedFootholdThenStanding`;
- `RecoveryStepping.ABackwardPushBeyondTheNoStepThresholdIsCapturedByAStep`: 11.5 N·s backward stands with the step and falls without;
- `RecoveryStepping.NoStepIsTakenStandingUndisturbedOrAfterASmallPush`.

## D-045 Review of 94a2b95, finding 8: no allocation in the operational control path (2026-12-13)
**Verified (94a2b95).**
- The WBC allocated on contact-mode changes: 129–262 allocations per run, about twice per step. Its problem, hard sets, level rows and level QP backends were re-sized with the active contacts and tasks, and HPIPM re-created its workspaces when dimensions changed.
- The phase-1 failure classification was sized on its first failure.
- The apps allocated a `MotorCommand` every tick.
- No test covered the complete tick.

**Fixed.**
- **One workspace per contact pattern** (bitmask of active contacts), each with its own lexicographic solver and level backends. Sizes are fixed per pattern, so nothing is re-sized.
- **Inactive tasks keep their rows as zero rows.** Level sizes depend on the pattern alone. A level whose tasks are all inactive is skipped like an empty one. Zero rows leave XᵀX, the gradient and null(X) unchanged, so the solution is the same up to rounding.
- **`WholeBodyController::prewarm`**, called by both controllers' `initialize`, does three things:
  - reserves every task's matrices at the widest pattern;
  - solves every contact pattern once;
  - sizes each pattern's failure classification.
- **Operational tick:** the apps' motor command and `ControlLoop`'s buffers are persistent.
- **Fault injection:** `injectSolverFailures`.
- **Not pre-warmed:** the WBC's optional proximal refinement (off by default, D-039). With it enabled, its buffers allocate on first use.

**Test** (`RealTimePath.CompleteOperationalTickDoesNotAllocateIncludingTransitionsAndFailures`; RT thread, per-thread counter). The complete tick runs: observation check → KF → state check → MPC + WBC (realtime scheduler, MPC on its worker) → supervisor. Over 2599 ticks of walking it covers:
- 11 contact transitions;
- policy handoffs;
- a premature touchdown, giving a contact loss and re-contact;
- 3 injected level-QP failures (classified, torque reused);
- 40 ticks of invalid observations, giving Damping.

Result: **0 allocations.**
- The existing tests now also require 0 on contact-change ticks (lockstep: 7 ticks; realtime: all of them).
- The test's own `sim.groundTruth()` allocates; it was moved outside the measured window. It had been counted at first (2 per tick).

**Regression:**
- Walk matrix: identical end states.
- WBC demo matrix: 13 of 14 identical. Hierarchical stepping, the marginal demo (D-039), differs: 8 touchdowns, no failure, max CoM error 3.43 vs 3.25 cm, pelvis 0.30 vs 0.22 rad. The zero rows change the floating-point summation order.
- WBC latency +2–6 % median in the demos; within noise in walking.

## D-046 Review of 94a2b95, finding 9: multi-seed robustness (2026-12-13)
**Verified (94a2b95).** M11 was a smoke test: one seed per cell, friction and command delay only. None of the following existed:
- mass or inertia mismatch;
- torque-limit reduction;
- sensor bias;
- contact-timing uncertainty;
- solver-failure injection.

**Infrastructure.** All of it is simulation-only; the controllers keep the URDF model and limits.
- **Simulator options:**
  - `link_mass_noise`: every body's mass and inertia scaled by max(0.5, 1 + σN(0,1));
  - `torque_scale`: the plant's motor torque limits;
  - constant sensor biases `bias_q`, `bias_gyro`, `bias_accel` and `bias_orientation`. The orientation bias is a fixed body-frame rotation of the IMU quaternion.
  - Every draw comes from `simulation.seed`. The existing options are `mass_scale` and `torso_com_dx/dy` (D-041) and `friction`.
- **`g1_mpc_sim` flags:**
  - `--random-faults P_MPC P_WBC`: an injected MPC solver failure per MPC period with probability P_MPC, and an injected WBC level-QP failure per tick with probability P_WBC;
  - `--random-touchdown-delay MAX`: re-armed every 0.1 s, each foot's next touchdown is detected U[0, MAX] s late;
  - the fault RNG is seeded from `simulation.seed`.
- **Absolute pelvis-tilt metric** (ground truth). The orientation error printed so far is relative to the plan, and the plan starts at the measured state, so it cannot see a drift.
- **`scripts/robustness_seeds.py`:** 50 seeds per axis by default; outcome per run walk / stop / fall; Wilson 95 % intervals.
- **Tests:**
  - `Simulator.PlantMismatchAndSensorBiasesFollowTheSeed`: torque limit, per-link mass draw, seed determinism;
  - `Simulator.ImuBiasesAreConstantAndAppliedOnce`.

**Protocol.**
- **Task:** walk at 0.1 m/s with the MPC (O1 RTI-1) + weighted WBC, lockstep, supervisor on. 12 s runs (stepping from 2 s); the KF axes and a 10-seed subset of the others also at 30 s.
- **Outcomes:**
  - *walk*: no fall, still stepping at the end, at least half the nominal distance;
  - *stop*: no fall, but the gait was stopped (bounded recovery, D-041, or a supervisor hold);
  - *fall*: base below 0.4 m.
- **Axes:** PLAN M10's ranges, plus a sensor-bias axis that PLAN does not ask for.

| axis | per-seed draw |
|---|---|
| mass | total mass × U(0.9, 1.1), and every link ± 10 % (σ) |
| com | torso CoM shifted U(±2 cm) in x and y |
| friction | plant μ U(0.4, 1.0) (controllers assume 0.6) |
| torque | plant torque limits × U(0.8, 1.0) |
| noise | KF; twice the nominal sensor noise (PLAN's sensor criterion) |
| sensor | as noise, plus constant biases (σ): encoders 2 mrad, gyro 5 mrad/s, accelerometer 0.05 m/s², IMU orientation 5 mrad |
| delay | command delay U(2, 10) ms and observation delay U(0, 4) ms |
| contact | plant μ U(0.5, 1.0), and every touchdown detected U(0, 60) ms late |
| solver | 1 % of MPC solves and 1 % of WBC ticks fail (injected) |
| combined | KF, nominal noise, and every perturbation above at moderate levels (biases at 40 %, 0.5 % failures, 30 ms touchdown delays) |

*The bias magnitudes are assumptions, not G1 data.* No IMU or encoder specification was available, and none is invented. The values are typical of MEMS IMUs and absolute encoders.

**Results** (`benchmark_logs/r9_robustness.txt`):

| axis | 12 s, 50 seeds: walk / stop / fall | 30 s | max pelvis tilt at 30 s (no-fall runs; nominal 0.079 rad) |
|---|---|---|---|
| mass, com, friction, torque, delay, contact, solver | 50 / 0 / 0 each (walk CI 92.9–100 %) | 10 seeds each: 10 / 0 / 0 | ≤ 0.100 rad |
| noise | 49 / 1 / 0 | 49 / 1 / 0 (walk 98 %, CI 89.5–99.6 %) | median 0.115, max 0.163 rad |
| sensor | 42 / 4 / 4 (walk 84 %, CI 71.5–91.7 %) | **37 / 3 / 10** (walk 74 %, CI 60.4–84.1 %; no fall 80 %) | median 0.136, max 0.407 rad |
| combined | 50 / 0 / 0 | 50 / 0 / 0 | median 0.105, max 0.140 rad |

- **PLAN M10 (≥ 90 % success near nominal):** met on every axis PLAN lists, at 12 s and at 30 s.
- **The added sensor-bias axis is not met.**
- **Censoring is real.** The 12 s runs understated the sensor-axis failures by more than half, because its falls come late: between 4.7 and 26 s.

**Failure found and fixed: late touchdowns missed on a biased estimate.** In 2 of the first 6 sensor-axis falls (seeds 6 and 11) the swing foot was on the ground. In seed 6 it carried 90–160 N of true normal force, while the KF's estimated sole height stayed between 1 and 4.5 mm. The 1.5 mm touchdown criterion never fired. The planner held the late swing, the MPC planned a swing foot that was standing, and the gate rejected the plans as stance residual and defect. The policy went stale, and the robot fell.

Estimated sole height in real contact over the 50 sensor-axis seeds (n = 4.0e5 loaded-stance ticks):

| statistic | value |
|---|---|
| median | 0.0 mm |
| P99 | 2.1 mm |
| P99.9 | 3.4 mm |
| max | 8.5 mm |

The 1.5 mm criterion lies below P99.

- **Fix:** while the planner holds a late swing (`GaitPlanner::holding`), the criterion is `mpc.late_touchdown_height` = 5 mm (about 1.5 × P99.9). Outside the hold the 1.5 mm criterion is unchanged.
- **Why the hold:** the touchdown is already due and the swing target is below the ground, so a false detection means at most a 5 mm drop, and D-043's early-touchdown handling covers it.
- **Rejected trigger:** a second one, a sole that stops descending, was tried. The height trigger alone gives results identical to both triggers together; the stall trigger alone does not save seed 6. It was removed.
- **Effect:** sensor-axis falls at 12 s went from 6 to 4. The other 7 axes are unchanged: 350 runs with identical outcomes and distances. The walk matrix is identical.
- **Re-checks:** the D-044 push survive/fall pairs and the D-043 runs all reproduce (log).
- **Test:** `ContactMismatch.LateTouchdownIsDetectedOnABiasedEstimate`, seed 6. It falls at 0 steps with the trigger disabled and walks with it.
- **Seed 6 still falls in the 30 s run, at 21 s.** All 10 falls at 30 s latch the base-tilt fault (0x8), seed 6 included, which is consistent with the open failure below. The latched mask does not record which fault came first.

**Open failure, [C]/[S]: pelvis pitch diverges under gyro and orientation biases together.** The 4 remaining 12 s falls (seeds 4, 19, 36, 46) all go the same way:
1. The true pelvis tilt grows over seconds, from 0.05 to 0.6 rad. The KF's orientation error stays ≤ 0.024 rad, so this is a real tilt, not an estimation error.
2. The supervisor's tilt limit (0.6 rad) latches Damping, and the robot falls.

- **The plan-relative orientation error stays ≤ 0.03 rad throughout.** The WBC tracks a plan that follows the tilt.
- **Bias ablation** on those seeds:
  - noise only, or any single bias: no fall, max tilt 0.09–0.16 rad;
  - gyro + orientation biases: falls in 2 of 2 seeds;
  - gyro + accelerometer, or accelerometer + orientation: no fall;
  - all biases except encoders: falls in 4 of 4.
- **Source check** (seed 4; temporary diagnostic build): until about 5 s the plan brings the pitch back toward the zero reference within the horizon. From about 5.2 s the plan's own terminal pitch exceeds the measured one (−0.16 against −0.11 rad at 5.4 s; −0.52 against −0.35 rad at 6.0 s). *Observation, not a diagnosis:* once the tilt has grown (about 0.1 rad), the MPC's own plan extends it. This rests on one seed, and the plan returned toward upright while the tilt was already elevated. A plan that extends the pitch is equally consistent with a state that is already lost, so cause and consequence are not separated. The mechanism, whether the MPC's response to the biased initial state, the tracking, or their interaction, is not identified.
- **Not done:** `sigma_ori`, `max_tilt` and the bias magnitudes were **not** tuned to clear the sweep.
- **Consequences:**
  - an IMU whose orientation and rate biases are both at the assumed level would make walking fail within about 30 s in 20 % of cases;
  - a hardware IMU's bias specification, a bias-estimating estimator (PLAN's E2, invariant EKF with biases) and the MPC-side mechanism are prerequisites for hardware walking.
- **Stops.** The 3–4 sensor-axis *stops* and the one noise-axis stop are the bounded recovery working as designed (D-041): stale policies, the gait stopped, standing, no fall.

**Did each perturbation take effect?** (checked on single runs)
- **Solver:** 43–74 WBC failures per 12 s run (1 % of about 6000 ticks is 60), and 3–20 MPC rejections per run (injected failures plus gate rejections).
- **Contact:** a 60 ms delay raises the max pelvis error from 0.031 to 0.045 rad and the longest mismatch from 20 to 32 ms, and costs 1 cm of the walked distance.
- **Delay:** the plant reports, for example, command delay 0.008 s and observation delay 0.003 s (3 steps).
- **Torque: the axis is non-binding at this task.** Peak |τ| is 0.48 of the URDF effort, so 0.6 of a −20 % limit, and the tilt equals nominal.
- **No failure boundary located.** The all-pass axes do not locate one, so there are no success curves. Harder tasks (faster walking, pushes) or wider ranges would be needed.

**Not covered:**
- realtime solve times in the loop (lockstep; the delay axis covers command and observation delays only);
- terrain;
- speeds above 0.1 m/s;
- pushes while walking;
- biases that drift over time;
- actuator dynamics beyond the motor law.

The ground-truth axes use ground truth for the state.

## D-047 The D-046 IMU-bias instability: diagnosis (2026-12-13)
**Owner decisions of 2026-12-13** (they close the open choices of D-040 and D-043/D-046):
- a single invalid sensor packet must not latch Damping: bounded fault-tolerant handling (open, next);
- a recoverable joint-limit violation in single support must not unconditionally Damp: contact-aware constrained recovery (open, next);
- no GitHub release yet; the 16 videos are kept locally (HANDOVER §1).
The IMU-bias instability was given the highest priority. It was not to be removed by tuning `sigma_ori`, `max_tilt` or the injected bias sizes.

**Question.** On the D-046 sensor axis (KF, twice the nominal noise, constant biases with σ: gyro 5 mrad/s, accelerometer 0.05 m/s², IMU orientation 5 mrad, encoders 2 mrad), 10 of 50 30-s walks fell and 3 stopped. The pelvis pitch diverged; the mechanism was unidentified.

**Tools** (`a938b4a`; simulation only). The per-tick CSV of six configurations, timing columns excluded, is identical to `a3c18a1`.
- **Simulator:** fixed bias offsets (gyro, accelerometer, orientation) added to the drawn biases; a separate measurement-noise seed.
- **`g1_mpc_sim` logs:**
  - `--diag-csv` (500 Hz): true vs estimated orientation, rate, velocity and position; true and estimated centroidal angular momentum and the MPC's x₀; the WBC orientation reference, rate and error; momentum-task references; contact confidence; policy wrenches; estimated soles, WBC anchors, planner footholds, true soles; NIS;
  - `--horizon-csv` (per MPC solve): orientation and momentum over the whole horizon, wrenches per stage, cost per group (`CentroidalOcp::stageDiagnostics`), active cone, joint and force-cap rows.
- **Substitutions:**
  - ground truth per channel (orientation, rate, velocity, position, joints) and per consumer (MPC x₀, WBC, touchdown detection): `--mix*`;
  - oracle removal of the true bias per consumer (`--oracle-gyro/--oracle-ori kf|ctl|both`);
  - a consistent position-and-velocity ramp on the ground truth (`--drift-pos`).

**Reproduction.** All 10 falls and 3 stops reproduce exactly (times, latched faults). Two signatures:
- 8 seeds latch BaseTilt with controller-failure and joint-position faults while walking;
- seeds 23 and 48 latch BaseTilt + PolicyStale after the gait had stopped. A short stale episode at about 6 s stops the gait by design (D-041); the robot then stood for 7 s while the load moved onto one foot (152/158 N → 5/333 N).
- Of the stops, 16 and 25 stay up for 90 s; 33 falls at 81 s.
- `--no-safety`: all 10 still fall. The supervisor's joint-position Damping is a consequence, not the cause.

**1. Single biases, no noise** (seed 1, 20 s; mean true tilt over 5–20 s minus the unbiased run).
| bias | standing | walking 0.1 m/s |
|---|---|---|
| roll or pitch rate gyro, 5 mrad/s | **falls in 12–17 s (8 of 8: ±, x/y, 5 and 10 mrad/s)** | offset 5.3 s × b (roll), 4.6 s × b (pitch); max tilt 0.087–0.124 |
| yaw rate gyro, 5 mrad/s | roll 0.014 | 0.0015 |
| IMU orientation β, 5–10 mrad | offset 1.5 β (roll), 2.7 β (pitch) | 3 β (roll), 1.7 β (pitch) |
| accelerometer, 0.05–0.1 m/s² | ≤ 0.0073 rad | ≤ 0.0006 rad |
| encoders, 2 mrad (σ) | — | 0.081 max tilt (no change) |
"Each single bias survives" (D-046) held for walking only. **Standing on the KF with a 5 mrad/s roll or pitch rate bias falls: a new [S] failure**, found here.

**2. The gyro-bias path is the estimator, not the MPC.** Standing b_y = 5 mrad/s; walking b_x.
- *Oracle "kf"* (the KF receives the unbiased gyro; the controller still sees the biased rate, so the MPC's x₀ and the WBC's momentum task carry a phantom angular momentum I·b ≈ 0.017 N·m·s):
  - standing: no fall, tilt 0.001 rad;
  - walking: offset 0.0005 rad (baseline 0.026).
- *Oracle "ctl"* (the KF biased, the controller unbiased): standing falls; walking offset unchanged.
- **Mechanism.**
  - The KF's foot-at-rest row v_b = −R(ω_m × fk + J q̇) uses the raw rate, so the velocity estimate is biased by −R(b × fk). Measured +3.8 mm/s for b_y = 5 mrad/s and |fk_z| ≈ 0.75 m, constant from the first update.
  - The stance feet are random-walk states, so base and feet drift together. The estimated sole minus the WBC anchor, minus the planner foothold and minus the true sole all grow at 3.6 mm/s.
  - The innovations stay consistent: NIS ≈ 0. The gate and the validity flag cannot see it.
- **Earliest systematic deviation:** the velocity-estimate error at the first KF update. The first true deviation comes under the WBC alone, before the MPC starts (t < 1 s): the true CoM moves at −3.9 mm/s to keep the estimated CoM still.
- *Sensor-model consistency:* mean[Log(RₖᵀRₖ₊₁)/dt − ω_gyro] = −b exactly. The simulated quaternion and gyro are mutually inconsistent by the gyro bias. An estimator that calibrated the gyro against the quaternion's rate would pass this axis by construction. D-048 does not use the quaternion's tilt; its heading is used, and that is stated there. Whether the G1's vendor quaternion is consistent with its raw gyro is unknown.

**3. Standing is drift-intolerant** (ground truth plus a consistent ramp on position and velocity, every consumer, no estimator, 30 s):
| ramp | 0.5 mm/s | 1 mm/s | 2 mm/s | 3.8 mm/s | −3.8 mm/s (x) | 3.8 mm/s (y) |
|---|---|---|---|---|---|---|
| standing | tilt 0.10 | tilt 0.19 | fall 18.7 s | fall 11.3 s | tilt 0.27 | fall 24.2 s |
| walking | ≤ 0.10, no fall | | | | | |
- The standing references (WBC contact anchors, planner footholds, and the CoM between them) are fixed in the estimate frame. Walking re-anchors at every touchdown.
- Horizontal position is unobservable for every estimator of this class. A bias-aware estimator removes the bias-driven drift, not the random walk: KF noise-only standing 300 s ends at tilt 0.113 with 20 % of plans rejected (stage-0 stance residual).

**4. Orientation bias** (walking, roll 10 mrad):
- oracle "ctl" (the controller sees the true orientation): offset 0;
- oracle "kf": −0.030.
The effect goes through the controller's measured orientation only. Standing, both paths contribute (pitch −0.026; kf −0.018, ctl −0.007).

**5. Fifty seeds, 30 s, KF, noise + biases** (falls / supervisor stops without a fall).
| variant | falls | stops |
|---|---|---|
| as D-046 | 10 | 3 |
| other noise realization (`noise_seed`) | 7 | 0 |
| no gyro bias | **2** | 1 |
| no IMU-orientation bias | 6 | 1 |
| no accelerometer bias | 10 | 3 |
| no encoder bias | 10 | 2 |
| oracle: gyro bias removed (KF and controller) | 1 | 2 |
| oracle: gyro and orientation biases removed | **0** | **0** |
| noise only / biases only (the 10 failing seeds) | 0 / 0 | 0 / 0 |
- Per-consumer truth on the dynamic channels (orientation, rate, velocity), with the estimated position shared, gave: MPC 16 falls, WBC 0 (1 stop), touchdown detection 1 (1 stop).
- These rows are confounded: truth in one consumer and estimates in the others create an MPC–WBC inconsistency of their own. They are hints only. The earlier all-channel version (position included) turned the shared drift into a differential offset and is discarded.

**6. Not the MPC formulation or the optimizer.**
- The phantom momentum is harmless (oracle "kf").
- The plans saturate their cones only in the last second before a fall (seed 4: 100–350 active cone rows over the horizon, base-position cost dominating), a consequence of the lost balance.
- An absolute WBC orientation reference (`--abs-base-ref`) reduced walking tilt to 0.01–0.03 but did not prevent the standing fall (17.5 s) or seed 48. It stays a diagnostic.

**Origin.** Estimation in closed loop with references held in the estimate frame.
- The gyro bias enters the KF's foot-at-rest velocity row, and the estimate frame slides.
- Standing references are fixed in that frame: divergence.
- Walking references are re-anchored at touchdowns, leaving steady offsets amplified 3–5×.
- The IMU orientation offset reaches the controller's tilt directly, amplified 1.5–3×.
- Noise widens the distribution around these offsets: the walking falls need both noise and bias.

Not NMPC dynamics, optimization or WBC tracking alone. `sigma_ori`, `max_tilt` and the bias sizes were not changed.

**Consequences.**
- D-048: a bias-aware estimator.
- D-049: drift-consistent standing references.
- Both are needed: the drift test above fails without D-049 whatever the estimator.

## D-048 Bias-aware error-state EKF (2026-12-13)
**Decision.** `estimation::ErrorStateEkf` (MATHEMATICS §15) is the estimator recommended for the G1. `KinematicKf` stays as the experimental baseline, behind the new `StateEstimator` interface, which now has two real implementations. Selection: `g1_mpc_sim --estimator ekf|kf`.

**Design** (each choice from a measurement).
- **State:** R (body-frame SO(3) error), v, p, two stance soles, b_g, b_a: 21 error states. Analytic Jacobians, checked against central finite differences (transition 1e-5; foot rows 1e-8).
- **Foot rows:** the KF's kinematic position, foot-at-rest velocity and flat-ground height, with the bias as a state in the velocity row.
- **Flat-sole rows (2 per stance foot), added after a failure.** Without them:
  - the tilt was separable from a horizontal accelerometer bias only through rotation;
  - two flat feet side by side fixed the roll only;
  - after 3 s standing a pitch-rate bias was 13 % estimated, with 0.018 rad tilt error.
  With them: within 1 %, 0.6 mrad tilt error.
  The tilt is then referenced to the leg kinematics, so encoder offsets of the leg chain limit it.
- **IMU quaternion:** its tilt is used at reset only. Its heading is a 1-row measurement (default 0.01 rad), added after a failure:
  - without it the yaw-rate bias was mis-estimated while walking (0.01 rad/s, heading error 0.08 rad);
  - 27 of 50 noise-only walks and 29 of 50 sensor-axis walks fell;
  - the heading row, or freezing b_g,z, fixed all 6 failing seeds tried.
  The KF uses the IMU heading too. In this simulator the heading is consistent with the gyro by construction (D-047), so the yaw-rate bias is calibrated against it; the roll and pitch rate biases are not.
- **Robustness parity with the KF (D-040):** time stamps, input checks, gap → invalid, checked Cholesky, rollback, per-foot χ²₉ gate, confidence scaling. 0 allocations per update (`RealTimePath`).

**Observability** (stated, not assumed; MATHEMATICS §15).
- Unobservable: the horizontal position and the yaw, as for every estimator of this class; a constant IMU-quaternion offset (not used); joint-encoder offsets; the heading reference.
- Observable with the flat-sole rows: tilt, roll and pitch rate biases, and the horizontal accelerometer bias.
- The yaw-rate bias is weakly observable from the kinematics alone.

**What the sensor axis tests now.**
- `bias_orientation` no longer reaches the controller's tilt: the quaternion's tilt is not used.
- The equivalent tilt stresses the EKF cannot shortcut are still in the axis:
  - the accelerometer bias (0.05 m/s² ≈ 5 mrad through gravity);
  - the encoder bias (2 mrad per joint ≈ 3.5 mrad through the flat-sole rows).
- The gyro-rate inconsistency of the simulated quaternion is not used for roll and pitch.

**Results** (identical seeds, noise, biases, references and controller parameters; walking 0.1 m/s; supervisor on; code `fd961d3`).
| | KF | EKF |
|---|---|---|
| sensor axis, 50 seeds, 30 s | walk 37 / stop 5 / fall 8 | **walk 50 / stop 0 / fall 0** (Wilson 95 % walk 92.9–100 %); max tilt median 0.094, max 0.105 rad |
| noise axis, 50 seeds, 30 s | 49 / 1 / 0 | 50 / 0 / 0; max tilt median 0.092, max 0.107 |
| standing, one 5 mrad/s roll or pitch rate bias (no noise, re-anchoring off) | falls (12–16 s) | stands, tilt ≤ 0.012 |
| standing, one 10 mrad orientation or 0.1 m/s² accelerometer bias | tilt ≤ 0.038 | tilt ≤ 0.025 |
| gait matrix (stand, step, forward 0.2, backward, lateral, turn, arc, stop) | all pass | all pass; tilts 0.009–0.103 |
| standing 300 s, noise + sensor-axis biases (seed 4) | — | no fall; tilt 0.204 without D-049, 0.056 with it |
- Bias estimates after 300 s standing (seed 4): gyro (8.78, 0.70, 5.96) mrad/s against the true (8.71, 0.72, 5.96).
- The KF's 8 falls in this table include D-049 (re-anchoring), so the comparison isolates the estimator.
- Zero falls in 50 bounds the fall rate below 7.1 % (95 %, one-sided).
- **Held-out seeds, longer runs** (seeds 101–200, never used for any choice, 60 s, same parameters):
  - EKF: **walk 95, stop 5, fall 0**. No fall in 100 bounds the fall rate below 3.0 % (95 %); Wilson 95 % for no fall is 96.3–100 %.
  - All 5 stops have one signature: after 3 steps, at a touchdown, 7–9 consecutive plans failed the gate (RTI defects 1.1–1.9e-3 m²/s against 1e-3; planned stance rows 1.7–2.4 cm/s against 1 cm/s). The bounded recovery (D-041) then stopped the gait, which by design does not resume; the robot stood for the remaining 55 s, supervisor Nominal.
  - This is a margin of the D-041 gate under estimator noise at touchdowns, not an estimator fault. It is not tuned away here (the gate and the iteration count stay). It is open: candidates are resuming the gait after a completed recovery, or a second SQP iteration after a rejection.
- **Other axes on the final code** (12 s, 50 seeds, KF as in D-046): mass, CoM, friction, torque, delay, contact, solver and combined 50 / 0 / 0 each; noise 49 / 1 / 0; sensor (KF) 41 / 5 / 4. Combined on the EKF: 50 / 0 / 0. Logs: `benchmark_logs/r11_imu_bias.txt`.

**Not validated:** any hardware property. The vendor quaternion's consistency with the raw gyro, the real sole's flatness and compliance, and the encoder offsets are unknown. Jetson timing of the EKF was not measured.

## D-049 Drift-consistent standing references (2026-12-13)
**Problem** (D-047 §3). The estimate's horizontal position is unobservable and drifts. Standing kept the stance anchors and footholds captured once, in the drifting frame: the controller moved the true CoM against the drift and fell at 2 mm/s within 19 s. Walking re-anchors at every touchdown and was unaffected.

**Decision.** While standing, both anchors and both footholds follow the common-mode displacement of the estimated soles in x and y.
- Lag τ = 1 s, at most 1 cm/s; the LIP anchor moves with them (MATHEMATICS §14, "Standing re-anchor").
- Config: `mpc.standing_reanchor_tau`, `mpc.standing_reanchor_max_rate`; τ = 0 restores the previous behaviour.

**Why the common mode only (measured).**
- A first per-foot version accepted the feet's creep on MuJoCo's soft contact: the feet spread by 7 cm and yawed over 250 s.
- The MPC's stance rows, still holding the feet's yaw, then failed the stage-0 stance-residual gate. From 160 s the rejections rose to 100 %, the policy went stale at 234 s, and the joint hold engaged.
- The estimate frame drifts as a rigid body, while a creeping foot moves relative to the other. The common mode follows the drift and leaves the position hold acting on the creep.

**Results** (ground truth, plus a consistent position and velocity ramp in the state, 60 s standing):
| ramp | before | after |
|---|---|---|
| 3.8 mm/s (x) | fall 11.3 s | tilt 0.029 |
| 3.8 mm/s (y) | fall 24.2 s | tilt 0.024 |
| 10 mm/s (x) | — | tilt 0.077 |

**Standing 300 s** (one run per case: not a multi-seed result):
| case | before | after |
|---|---|---|
| KF, noise only | tilt 0.113, 2990 plans rejected (20 %) | tilt 0.022, 0 rejected |
| EKF, noise only | tilt 0.100, 1904 rejected | tilt 0.016, 0 rejected |
| EKF, noise + biases | tilt 0.204, 6 rejected | tilt 0.056, 2 rejected |
| ground truth | — | unchanged (tilt 0.002, net shift 0) |

**Other effects.**
- The KF on a 5 mrad/s pitch-rate bias stands with D-049 (60 s, tilt 0.03), where it fell at 11.9 s before. D-049 is not a substitute for D-048: on the 50-seed sensor axis the KF still falls 8 times, the EKF none.
- `contacts` summary line: net re-anchor shift.

**Limits.**
- Common-mode creep (the whole robot sliding) is indistinguishable from drift and is accepted at ≤ 1 cm/s.
- Yaw drift is not re-anchored. The EKF's heading follows the IMU heading.

## D-050 Fault-tolerant observation handling (2026-12-14)
**Owner decision (2026-12-13).** A single invalid sensor packet must not latch Damping. Invalid observations must still never reach the estimator, Pinocchio, the MPC or the WBC, and NaN/Inf must never propagate. The following must be distinguished: isolated invalid, missing, repeated invalid, and persistent communication failure. Recovery must be bounded and degraded, and must escalate when the state becomes unreliable or the interval expires. Stale commands must not be reused indefinitely. Critical faults keep their immediate emergency handling. The 10 ms watchdog is an initial simulation candidate, not a hardware threshold.

**Design** (MATHEMATICS §13, "Observation faults").
- **Classification:** `SafetySupervisor::assessObservation` classifies each packet against the newest accepted one: fresh, late, corrupt, repeated (missing), out of order, future.
- **Bridging:** a non-fresh packet within the bounds (gap since the newest accepted measurement ≤ 10 ms, ≤ 50 bad ticks in the last 250) is bridged. The tick is Degraded and the controller runs on `StateEstimator::extrapolate`: the last accepted IMU sample held, joints advanced by their last velocities, the covariance propagated, and the filter itself unchanged.
- **Escalation:** beyond the bounds, kSensorLost, a hold-type fault: Fallback from double support, holding the newest valid joints; otherwise Damping.
- **Timestamps:** states carry the time they refer to and their newest measurement time; checkpoint 2 bounds both.
- **Selection:** `SafetySettings::bridge_observation_faults`. The struct default keeps the pre-D-050 emergency, so an unconfigured deployment keeps the validated behaviour. The simulation configuration turns it on.
- **Two measured corrections during validation:**
  - *While the link is lost,* the state's invalidity is not also an emergency: it is a consequence, and the link-loss response decides. Without this, a standing outage went to Damping and the robot fell; with it, the joint hold kept it up.
  - *In Fallback,* a further hold-type fault, or a state invalidated by the outage, does not escalate. The joint hold does not use them, and the controller resuming after the outage reports its advanced planner's contact set, not the held robot's. Without this, 22 of 22 walking runs with 12 ms delays went from the hold to Damping when fresh packets returned, and fell. Tilt still escalates.
- **Fault injection:** `sim::ObservationChannel` (simulation only) injects corrupt, dropped, delayed, reordered and intermittent packets in several windows. `g1_mpc_sim --packet-fault`; `scripts/packet_fault_sweep.py`.

**Results** (EKF, bridging on; `benchmark_logs/r12_packet_faults.txt`). Each variant was started at 22 onsets across one walking cycle and at 5 while standing.
| fault | outcome (walking 22 + standing 5) |
|---|---|
| 1 invalid packet; 4 consecutive invalid; 4 missing; every packet 6 ms late for 0.5 s; 20 ms of reordering; every 10th packet invalid for 1 s | **bridged in all 27**, no escalation, no fall; longest bridged gap 9 ms; max tilt unchanged (0.083 walking, 0.003 standing) |
| 6 consecutive invalid (12 ms); 50 ms outage; every packet 12 ms late | escalated 8 ms after the onset in all 27. Walking: the joint hold at the 12 double-support onsets, Damping at the 10 single-support onsets |
| every 3rd packet invalid for 1 s | escalated after 304 ms (window bound) in all 27 |
- **No fall without an escalation in any of the 270 runs.**
- Every Damping while walking ends in a fall. That is the existing response (PLAN §9: a joint hold from single support is not assumed safe), and it is reached only beyond the bound.
- **One joint hold fell** (onset 4.20 s, all three gap variants, at 7.1–7.3 s). The escalation came in the unload just before a lift-off, so the hold froze a posture with the weight on one foot. A sensing loss there has no good response without sensing; it is stated, not tuned.
- **Fault-free runs are unchanged:** the per-tick CSV of four configurations is identical to `fd961d3`.
- **Tests:** classification, both bounds and the hold posture (unit); short faults bridged at every walking phase and standing; outage escalation by contact state with its latency; intermittent corruption; 0 allocations including bridged ticks and the link-loss transition.

**Not validated:** the 10 ms bound, the window and the rate are simulation candidates. The G1's real packet rate, its loss statistics and its DDS latency are unmeasured (M11 measured only the simulated bridge), and so is the firmware's behaviour when commands stop. Do not enable on hardware before those are measured.

## D-051 Joint-limit recovery in the safety supervisor (2026-12-14)
**Owner decision (2026-12-13).** A recoverable joint-limit violation must not unconditionally Damp. The requirements:
- preserve balance where physically possible, while preventing further motion toward the violated limit;
- distinguish approaching a limit, entering a nonviable state, small recoverable violations, and severe or hardware-critical faults;
- use a contact-aware constrained recovery with the existing WBC: brake and retreat, keep torque limits and contact-wrench feasibility, prioritize balance and viability over tracking, bound the duration, and certify every command;
- escalate otherwise.
- *Follow-up instruction:* no unconditional brake-to-zero constraint that can make the WBC infeasible. Account for stopping distance. Do not treat MuJoCo's joint limits as rigid stops; log the overshoot, limit-constraint forces, commanded torques, outward velocity and recovery duration.

**Measured first** (D-043 foot lifts: an upward force on the right ankle for 0.15 s; ground-truth state; 15 onsets per force over standing and one walking cycle; `benchmark_logs/r13_joint_limit_recovery.txt`).
- The violating joints are always the lifted foot's ankle (pitch or roll), driven by the force into the range limit.
- The WBC stays certified, with 0 failures, through every violation that the controller alone survives. It fails (57 QP failures) only where the controller falls anyway.
- The MJCF ranges are enforced by MuJoCo as soft constraints; plant joint limits can be disabled (`simulation.joint_limits`).

**Design.**
- **Supervisor** (`joint_limit_recovery`; on in the simulation configuration, off by default). A joint beyond its range by more than `position_margin` is a recoverable violation (Degraded, kJointRecovery) while all three hold:
  1. every command of the episode is certified by the WBC (`health.ok`);
  2. after a 0.1 s brake window the deepest joint no longer moves deeper;
  3. the episode is at most 0.5 s old.

  Otherwise the previous hold-type fault applies: Fallback from double support, Damping otherwise. The categories are:
  - *approaching:* the WBC's viability rows;
  - *small:* within the margin, Degraded;
  - *recoverable:* as above;
  - *severe:* joint velocity beyond its limit, a failed certificate, no progress or the deadline. These escalate.

  The overshoot depth is not a criterion. Past the URDF range the joint presses on a stop whose position and stiffness on the G1 are unknown, and in MuJoCo it is a soft constraint.
- **WBC.** The only hard joint-limit row stays the existing "no further outward acceleration" for a nonviable joint.
  - *Removed:* a hard brake-to-rest row (a ≤ −v/h) was tried. It can make the whole QP infeasible, and it changed no outcome (identical falls with and without it).
  - *Soft task, available but off:* `JointLimitRecoveryTask`. Beyond the range it is a PD back into it (position recovery plus outward-velocity braking). Inside, it applies the deceleration v²/2d that stops at the limit wherever the stopping distance v²/(2 a_brake) reaches the limit. Rows are weighted only where needed and never on a leg in the contact set (contact-aware). The full rigid-body dynamics, torque limits and cones stay the hard rows, so the task can never make the QP infeasible.
  - *Why the task is off by default:* at weight 500 without the contact mask it fought balance through a stance ankle (standing 180 N: 3/3 falls). With the mask it still did at 180 N. At weight 50 it is neutral within one run. Not shown to help.
- **Logging:** the deepest overshoot, MuJoCo's range-limit torque per joint and its impulse, the motor's inward impulse on violated joints, the plant's share, the commanded torque at the deepest point, outward velocity, and episode durations.

**Results** (falls; standing 3 onsets per force; walking 12 onsets per force).
| configuration | standing 150 / 180 / 220 / 250 N | walking 150 / 180 / 220 / 250 N |
|---|---|---|
| previous supervisor | 0 / 0 / **3 / 3** | 3 / 7 / 10 / 11 |
| **D-051 recovery** | **0 / 0 / 0 / 0** | **2 / 3 / 5 / 7** |
| no supervisor | 0 / 0 / 0 / 0 | 2 / 4 / 5 / 7 |
| D-051 + task (weight 50) | 0 / 0 / 0 / 0 | 2 / 2 / 4 / 7 |
| D-051, plant without range limits | 0 / 0 / 0 / 0 | 2 / 3 / 5 / 7 |
- **The supervisor-induced falls are removed.** What remains while walking is the controller's own limit: the no-supervisor runs fall at the same onsets. Recovery stepping after a large foot perturbation in single support is open (owner item 6).
- **Reliance on the simulator's limit reaction.**
  - With limits, MuJoCo's range constraint supplies a median 57 % of the inward torque impulse on the violated joints (99 % under the previous supervisor's Damping).
  - Disabling it changes **no fall outcome**. The episodes are longer (median 0.15 vs 0.09 s), and the overshoot is far deeper: median 0.50 rad, max 0.76 rad, against 0.10 and 0.23 rad.
  - So survival does not rely on the simulated stop, but the joint excursion does. A 220 N lift on the foot drives the ankle beyond its range whatever the controller does, and the G1's real stop is unknown. The recovery rule therefore uses certification, progress and time, not depth.
- **Tests:** the rule (certified, progressing, bounded; legacy) and the task's rows (unit tests); a 220 N standing lift recovered where the previous supervisor damps (closed loop).

**Not validated.** The 0.1 s brake window and 0.5 s deadline are simulation candidates. The G1's ankle stops, the PR-mode ankle actuation and the hardware response to a pushed joint are unknown. Do not enable on the robot.

## D-052 Adaptive RTI for the held-out stops; joint-hold support under sensing loss (2026-12-14)
**Owner instruction.**
- Investigate event-triggered adaptive RTI for the 5 held-out EKF stops (D-048). RTI-1 stays the baseline. Bounded extra iterations are allowed at contact transitions or excessive nonlinear defects, only if the measured deadline permits. Do not relax the gate. Compare RTI-1, RTI-2 and adaptive on the 5 seeds, the 100 held-out seeds and independent seeds; report latency, rejection bursts, walking and falls.
- For prolonged sensing loss, distinguish actual load-bearing support from the nominal contact set. Do not claim it solved.

**Adaptive RTI** (MATHEMATICS §9, "Event-triggered adaptive RTI"; `mpc.adaptive_iterations`, `mpc.adaptive_budget_us`; off by default).
- **Triggers:** the first stages' contact modes differ from the warm start's, which happens at an accepted early or late touchdown (the planner's clock jumps; a planned lift-off is already in the shifted warm start); or the gate rejects on a defect or stance residual.
- **Budget:** an extra iteration runs only if the tick's elapsed time plus its measured per-iteration time fits the budget. The deadline is the 20 ms policy delay.
- **Gate:** unchanged.

**Results** (EKF sensor axis, walk 0.1 m/s; laptop, Release, lockstep). Latency is the MPC's own measured time per tick.
| variant | 5 stopped seeds (60 s) | 100 held-out seeds 101–200 (60 s): walk / stop / fall | rejection bursts ≥ 3 (longest) | MPC time per tick |
|---|---|---|---|---|
| RTI-1 (baseline) | 5 stops | 95 / 5 / 0 | 42 (7) | median 8.5, P99 ≈ 12, max 14 ms (5 seeds, 3 jobs) |
| RTI-2 | **5 walk to the end** | **100 / 0 / 0** | 0 | median 18, **P99 22–23, max 27 ms: beyond the 20 ms deadline** |
| adaptive, 15 ms budget | 5 stops; every extra refused | — | — | as RTI-1 |
| adaptive, 18 ms budget | 5 stops | — | — | — |
| adaptive, 19 ms budget | 4 stops, 1 walks (seed 133) | 95 / 5 / 0 (111 extra iterations, 2354 refused) | 42 (7) | P99 median 13.0, worst P99 15.6, max 24.3 ms |
- **Why adaptive does not help within the deadline.** One RTI iteration costs about 8 ms on this laptop. In the rejection bursts at touchdowns the first iteration alone takes 10–12 ms, so a second does not fit the 20 ms policy delay exactly when it is needed.
- **RTI-2 removes every stop and every rejection burst but misses the deadline at P99.** On the Jetson the margin is worse; its timing is unmeasured.
- **This is a trade-off for the owner, not decided here:**
  1. make an iteration cheaper (profiling, owner item 6);
  2. lengthen the MPC period and policy delay (30 ms was stable, D-036) so that two iterations fit;
  3. accept the 5 % stops: safe, no fall.
- **Independent seeds 201–300** (30 s, never used for any choice; 6 runs in parallel, so the latency is somewhat inflated):
  | variant | walk / stop / fall | rejection bursts ≥ 3 (longest) | MPC P99 per run: median, worst; max |
  |---|---|---|---|
  | RTI-1 | 99 / 1 / 0 | 8 (6) | 14.1, 17.9; 40.6 ms |
  | RTI-2 | 100 / 0 / 0 | 0 | 25.2, 31.7; 36.2 ms |
  | adaptive (19 ms) | 99 / 1 / 0 (9 extra iterations, 1033 refused) | 8 (6) | 14.0, 17.4; 23.4 ms |
- RTI-1 stays the default.

**Joint hold under prolonged sensing loss** (D-050 found one hold, started in the unload before a lift-off, collapsing 3 s later).
- *Load share:* "double support" for Fallback was tried with the requirement that both feet carry at least 20 % of the commanded vertical load (no force sensors: the WBC's certified contact forces). It damped both unload-window cases, including one hold that had stood: one more fall. Kept as an option (`min_support_fraction`, 0).
- *Capturability:* Fallback requires the DCM at least 1 cm inside the two-foot support polygon (`min_hold_dcm_inside`; on in the simulation configuration). It is a necessary condition: a frozen posture with the DCM outside cannot stand. It changed no outcome: the collapsing hold had its DCM inside at the escalation and fell 3 s later. That is a slow failure of the frozen posture with one foot lightly loaded, not an instantaneous capturability violation.
- **Load-sensitivity correction (after review).** The adaptive budget tests wall-clock time, so lockstep outcomes depend on CPU frequency and load. The 100-seed sets ran 6 at a time unpinned, so their adaptive outcome is not reproducible. The five stopped seeds, rerun with each run pinned to its own P-core (`taskset`, unprivileged; binary and configuration snapshotted in `bench_results/pinned_final`):
  | runs | RTI-1 | RTI-2 | adaptive (19 ms) |
  |---|---|---|---|
  | 3 at a time (cores 1/3/5) | 5 stop; P99 ≈ 11 ms | (core shared: timing invalid) | **5 walk**; 8–19 extra iterations each; P99 ≈ 12.4, max 18.6–20.0 ms |
  | 5 at a time (cores 1–5) | 5 stop; median 9.4, P99 12.0, max 14.7 ms | 5 walk; median 19.7, **P99 23.6, max 26.8 ms** | **5 stop**; 0–1 extra iterations |
  | `--realtime`, 30 s, 2 seeds, 2 cores each | 2 stop; 1–2 deadline misses; policy age P99 14 ms | 2 walk; **180 and 302 deadline misses** (12–21 % of solves); age P99 32–42 ms | 1 walks, 1 stops; 1–2 misses |
  **Conclusion (replaces the one above):** within the 20 ms deadline adaptive RTI is marginal on this laptop; whether it helps flips with the turbo frequency and load, so it is not a dependable fix. RTI-2 removes the stops but its solves miss the deadline. In realtime its late policies are activated on arrival and the robot walked, at a latency outside what D-036 validated. The trade-off stands, and the Jetson will be slower.
- **The DCM hold condition is off in the simulation configuration** (`min_hold_dcm_inside = inf`): it changed no outcome, the same standard applied to the WBC recovery task. It stays available.
- **Prolonged sensing loss while walking is not solved.** Escalation in single support damps and falls (10 of 22 onsets). In double support the joint hold stands at 11 of 12 onsets for the 8 s simulated. No criterion tested predicts the remaining failure. Logs: `benchmark_logs/r12_packet_faults.txt` (addendum).

### Corrections after review (2026-12-14), applying to D-050 to D-052
- **Joint hold supervision (D-050).**
  - In Fallback with no usable state (the estimator invalid after an outage) the tilt check had been skipped. It now uses a valid packet's IMU quaternion; the G1 pelvis IMU has no mounting rotation (D-034).
  - In Fallback a joint beyond its velocity limit escalates to Damping (the hold is failing). Only the controller-derived faults stay latched.
  - On a bridged tick with a corrupt packet the total-torque clamp had been skipped (NaN-safe, but unclamped). It now uses the state's joints, the estimator's extrapolation.
  - Unit test `SafetySupervisor.BridgedClampFallbackTiltVelocityAndDepthCeiling`.
- **Severity ceiling (D-051):** `joint_recovery_max_depth` = 0.15 rad in the simulation configuration (struct default unbounded). A violation deeper than that is severe at once. It is a candidate tied to MuJoCo's soft range limits: every survived foot lift stayed within 0.119 rad; the falls had a median of 0.16 rad. It is **not** a G1 stop angle. The foot-lift outcomes are unchanged with it.
- **Wording (D-051):** what is shown is that *the supervisor no longer damps* recoverable violations. The WBC recovery task is off, so no controller-side recovery was added.
- **WBC cost:** the disabled recovery task had kept its 23 zero-weight rows in the least-squares problem (+25 % WBC time). A task with weight 0 is now inactive (no rows). Back to back on one core, against `6b64c4a`: median 235–237 vs 225–227 µs, P99 375–389 vs 366–375 µs.
- **Regression at HEAD with the shipped configuration** (bridging, joint-limit recovery, re-anchoring on):
  - walk matrix on ground truth and on the KF: identical to the committed logs (end positions within 0.0 mm), except walk-then-stop (0.5–1.4 mm, the D-049 re-anchoring after the stop);
  - walk matrix on the EKF: all stand, supervisor Nominal, but 16 instead of 17 steps and more gate rejections on clean sensors (2–14 per run against 0–8);
  - realtime: four cases Nominal, but overruns 0–27 per 15 000 ticks (the committed log had 0–1) and tick-work P99 1.1–1.4 ms (was 0.91–1.26). Not investigated further; this is stock-kernel laptop timing.
- **Not done:** the observability of the EKF (MATHEMATICS §15) is argued, not computed. No rank or Gramian check along trajectories has been run.
- **Process:** pinned binaries had read the live `mpc.conf` during the earlier sweeps, which was edited between some of them. Each D-052 table states its configuration; from now on the configuration is snapshotted with the binary (`bench_results/pinned_final`).

## D-053 RTI-2 / adaptive RTI at 50 Hz: evaluation protocol, fixed before any optimization (2026-12-14)
Owner request of 2026-12-14: make RTI-2 or adaptive RTI computationally viable at the 20 ms MPC period without changing the
problem, the constraints, the gate or the period. This entry fixes the comparison **before** any code is changed, so that
the evaluation cannot be tuned to it.

**Arms** (identical sensor realizations, plant parameters, commands and fault schedules per seed):
1. *Original RTI-1:* the Release binary of `c5ec2b6`, frozen in `bench_results/baseline_c5ec2b6/` (SHA-256 `5496abb2…`)
   with its configuration files (`config/`, passed explicitly) and `env.txt` (`scripts/snapshot_env.sh`). Project libraries
   are static, so later rebuilds cannot change it; it links only the pinned MuJoCo 3.17.0 and Pinocchio 4.1.0.
2. *Optimized RTI-1*, 3. *optimized RTI-2*, 4. *optimized adaptive RTI*: the code at the end of this work, each binary and
   configuration snapshotted the same way.

**Seed sets** (EKF, sensor axis of `scripts/robustness_seeds.py`: biases and twice the nominal noise; walk 0.1 m/s):
- the five stopped seeds 133, 163, 184, 195, 196 (60 s): first;
- held-out seeds 101–200 (60 s) and independent seeds 201–300 (30 s): already used in D-052, so not untouched;
- **untouched evaluation set: seeds 301–400, 60 s, sensor axis, EKF**; and, as a deterioration check, **all ten axes,
  seeds 301–320, 12 s**. Neither is run before the optimized arms are frozen.

**Latency protocol.** Latency is measured only in sequential runs, never in parallel sweeps: one run at a time, its threads
pinned to identified P-cores (CPUs 0–5; CPUs 3–5 had the lowest thermal-throttle counts at the start), variants
interleaved (A/B/A/B). Thermal-throttle counters, temperatures and frequencies are recorded before and after each run. The
laptop throttles under single-core load (core 2: 11 % of a 10 s spin at 95 °C at the start of this work), so every
latency number carries its throttle record. Robustness sweeps may run in parallel; their timings are not latency evidence.

### D-053 results: what was changed, and why each change keeps the problem
**Measured first** (instrumented `cc44464`, bitwise the computation of `c5ec2b6`; BENCHMARKS "RTI-2 / adaptive RTI at 50 Hz"). Baseline RTI-2 spent 62 % of a request in the QP path (HPIPM 42 %, projection 14 %), 21 % in derivative evaluation (3 passes), 7 % in linearization (3), 4 % in `referenceInput` (a `pinocchio::Data` constructed on each of its 25 calls) and 2 % each in trial-point evaluation and residuals. D-052's "budget" and latency had started inside `solveAndPublish()` and missed the measured state, the warm-start shift and the configuration (0.8 ms).

**Changes** (MATHEMATICS §4: "Work that full-step RTI does not need", "Stage-parallel evaluation"; §9 adaptive RTI):
1. *Full step without merit:* the penalty, the merit φ, the directional derivative and the value evaluation of the trial point exist only for the Armijo test, which a full step does not apply. Removed for `line_search = false`.
2. *No linearization after the last iteration* of a warm MPC tick (`SqpSettings::final_linearization`, on for the cold start): it fed only the reported residuals and `lastQp()`; the gate evaluates the returned plan itself. Resuming (adaptive RTI) evaluates that linearization once, where D-052 computed it twice.
3. *Workspaces:* `referenceInput` (FK of the two sole frames, the same products as `framesForwardKinematics`) and the gate's sole state reuse a `pinocchio::Data`; `stateReference` writes in place.
4. *Persistent worker pool* (`common::WorkerPool`): stage-local regions (evaluation, linearization, projection, recovery, KKT check, gate evaluations) with deterministic assignment and reductions in stage order; one `pinocchio::Data` and workspace per stage (already the case, D-019); no nested parallelism; helpers held (spinning) for one request and asleep between requests; serial execution stays the reference (`mpc.threads = 1`).
5. *Adaptive RTI against an end-to-end deadline* from the request stamp (`mpc.adaptive_deadline_us`, default the policy delay; `adaptive_margin_us` 1 ms), with a conservative iteration prediction (decaying maximum of measured warm iterations × 1.25) plus the gate and the copy; a plan certified before an extra iteration is published if the extra one does not end certified. `mpc.adaptive_budget_us` is refused with an error so that old configurations cannot silently change meaning.
6. *Late policies made explicit* (`mpc::classifyArrival`): on time, late (activated on receipt only within `mpc.max_policy_lateness`), expired (certified but later: discarded, never activated), rejected. The first default, 10 ms, was revised to the policy's validity (80 ms) after measurement (addendum "unpinned execution and the lateness bound"). The cold-start output in realtime is typically expired; the WBC keeps standing until the next on-time policy, as it did while waiting before.

**Numerical equivalence** (not a tolerance): closed-loop qpos logs of RTI-1, RTI-2 and adaptive RTI (unlimited deadline) are bitwise identical to `c5ec2b6` with the serial pool and with 3 and 4 threads; tests `ParallelMpc.StageParallelPlansAreBitwiseEqualToSerial` (plans and gate verdicts, `==`, RTI-1 and RTI-2 through a lift-off and an early touchdown, 1/2/4 threads; also under TSan) and `ParallelMpc.ResumedSolveEqualsOneLongerSolve`. The only deliberate numerical difference: the KKT checker's objective (diagnostic, never used for acceptance) is now a sum of per-stage sums.

**What is not changed:** the problem (dynamics, costs, every constraint), HPIPM's mode and tolerances (part C of the M1 benchmarks: SPEED is 0–23 % accepted; looser tolerances trade certification), the independent QP KKT acceptance, the gate and its thresholds, the 20 ms period and delay, RTI-1 as the default.

**Thread count.** Selected from end-to-end measurements, not assumed: 3 participants. In lockstep, 4 gave no further P99 gain (12.53 against 12.58 ms) because the extra spinning core lowers the turbo frequency of the core that runs the serial HPIPM solve.

**Results** (BENCHMARKS "RTI-2 / adaptive RTI at 50 Hz"; five stopped seeds × 60 s, interleaved, pinned).
- *Lockstep compute:* RTI-2 request → publication P99 17.54 → 12.58 ms (3 threads; 1.39×; serial changes alone 1.16×); RTI-1 9.08 → 5.77 ms.
- *Realtime with the WBC running:* RTI-2 on 3 threads P50 9.79, P99 13.20, P99.9 14.72, max 15.47 ms; 0 of 14 745 warm requests over the 20 ms deadline (baseline: P99 17.64, max 28.10, 14 over); arrival at the control thread P99 14.08, max 16.46 ms; every warm policy on time. Control tick P99 ≤ 0.70 ms in every run, max 1.33 ms (3 threads).
- *Outcomes:* RTI-2 and adaptive walk all five seeds in both lockstep and realtime; RTI-1 (original and optimized, bitwise equal) stops on all five. Adaptive RTI with the end-to-end deadline had **no rejected plan** on these seeds (one extra iteration at each early or late touchdown fits easily now).
- *The owner's targets* (RTI-2 P99 < 16 ms, 20 ms deadline, control tick P99 < 1.5 ms, no weakened certification) are met on this laptop. Allocation: the RT-path tests still count 0; the MPC worker and its helpers are not on the RT path.

**Not promoted yet.** RTI-1 stays the shipped default until the robustness sets (held-out 101–200, independent 201–300, untouched 301–400, ten axes) are evaluated for the optimized arms; see the addendum below. The Jetson is unmeasured: the margin found here (P99 13.2 of 20 ms) does not transfer.

## D-054 Hierarchical WBC torque continuity: investigation (2026-12-14)
Owner item 10. The strict hierarchical WBC produces far larger tick-to-tick torque changes than the weighted WBC (stepping: per-tick P99 10.4 against 0.2 kN·m/s); exact refinement made it worse (D-039 addendum).
- **Measured** (MATHEMATICS §11 "Torque continuity options"): not the ε-regularization's centre (re-centring it at the previous solution changed nothing in stepping and worsened single-leg), not rank changes (the levels' free dimensions never changed), not torque saturation (1 saturated tick in 15 000). Large rates cluster in double-support weight shifting: a lightly loaded foot's commanded normal force drops onto its bound while the top level is still exact; on the next ticks the top level (CoM, pelvis orientation) is unachievable (residual 1e-8 → 2) and the force switches back.
- **Hypothesis (not established):** a cross-tick cycle in which the lowest level's force distribution changes the motion until a hard row makes the top level infeasible. A numerical non-optimum of the HPIPM level QPs is not excluded (ε = 1e-5 lowered P99 by 20 %; ProxQP level QPs fail in this configuration, so no cross-check), and the limiting hard row was not logged.
- **Implemented options, all off by default** (no effect on any existing configuration): `wbc.continuity` (centred regularization), `task.torque_rate` (τ = τ_prev at a chosen level), `task.wrench_rate` (λ = λ_prev per contact at a chosen level). They keep every hard row; the first two keep every level's achieved rows (the task options change priorities only at the level where they are placed, which is stated per experiment).
- **None is a fix.** Continuity at the lowest level cannot act on a switch that the top level suffers; wrench continuity there made stepping fall at every weight tried. Wrench continuity at level 3 improved CoM tracking (10.5 against 34.3 mm) but raised the torque rates (P99 14.3 kN·m/s). Results: BENCHMARKS "WBC torque continuity".
- **Decision:** the weighted WBC stays the operational baseline; the hierarchical WBC stays as is for ORUMAI research, with these options available; **it is not taken under the MPC** (the owner's condition, satisfactory standalone continuity, is not met). A remedy needs a different hierarchy, e.g. an explicit load-distribution or CoP objective above posture; that changes strict priorities and is for the owner.

## D-055 EKF observability, computed (2026-12-14)
Owner item 11 ("numerical EKF observability analysis along standing and walking trajectories"); D-048 had argued it only.
- **Method:** the local observability Gramian of the filter's own linearizations over 1 s windows, including the touchdown re-initialization map (now exposed as `Linearization::Reset`, diagnostics only), scaled by prior standard deviations (MATHEMATICS §15, "Numerical check").
- **Result:** standing, the default filter observes 19 of 21 error directions; the two others are the horizontal translation of base and feet together (absolute position). Without the flat-sole rows the pitch tilt and the forward accelerometer bias become inseparable (scaled eigenvalue 1e-3); without the IMU heading row the yaw is unobservable (2e-6). Walking adds the swinging foot's position while it swings. This confirms D-048's argument and the two design choices (flat-sole rows, heading row) numerically.
- **Regression test:** `ErrorStateEkf.StandingObservabilityLeavesOnlyHorizontalTranslation`. Tool: `g1_mpc_sim --estimator ekf --ekf-observability WINDOW [--ekf-observability-csv F]`.
- **Not covered:** encoder offsets and the IMU quaternion offset are not in the filter's model, so the Gramian cannot speak about them; process noise is ignored (deterministic observability).

## D-056 Faster walking: 0.4 m/s on ground truth with RTI-2; the estimator is the limit (2026-12-14)
Owner item 11 (0.2, 0.3, 0.4 m/s). The shipped gait (t_swing 0.5, t_double 0.6, max_step 0.15 m) caps the speed at about max_step / (t_swing + t_double) ≈ 0.14 m/s whatever the command. Gait timings tried (lockstep, ground truth, 20 s; `bench_results/speed`):
| target | max_step / t_swing / t_double | RTI-1 | RTI-2 |
|---|---|---|---|
| 0.2 m/s | 0.20 / 0.5 / 0.5 | walks (7 rejected) | walks (0) |
| 0.2 m/s | 0.15 / 0.45 / 0.3 | walks (36) | walks (0) |
| 0.3 m/s | 0.20 / 0.4 / 0.25 | walks (24) | walks (0) |
| 0.3 m/s | 0.25 / 0.5 / 0.3 | walks (59) | walks (0) |
| 0.4 m/s | 0.25 / 0.4 / 0.2 | **stops after 4 steps** | **walks: 30 steps, 7.16 m in 18 s (0.40 m/s), 3 rejected, max \|τ\|/effort 0.81** |
| 0.4 m/s | 0.30 / 0.45 / 0.3 | stops after 8 steps | walks (25 rejected) |
- **On the estimated state it does not walk yet.** EKF, sensor axis (twice the nominal noise, biases), RTI-2, 10 seeds × 30 s: 0.2 m/s 7 / 1 / 2 (walk / stop / fall), 0.3 m/s 0 / 2 / 8, 0.4 m/s 0 / 0 / 10. At 0.4 m/s the EKF falls even with **clean sensors** (8.6 s; KF and nominal-noise variants too). With clean sensors it shows a 0.53 m/s velocity error before the fall, NIS up to 1042, and gyro biases "estimated" at up to 3.6 mrad/s where there are none.
- **A contributing model error (measured, ground truth):** the stance soles are not at rest at that gait. Under the ground-truth controller at 0.4 m/s their angular rate has median 0.26 rad/s and P99 2.2 rad/s, against 0.035 and 0.8 at 0.1 m/s (the feet roll), and their speed median 12 mm/s, P99 59 mm/s (1.6 and 30 mm/s at 0.1). The EKF's flat-sole rows (σ 0.01 rad) and foot-at-rest rows (σ 0.05 m/s) are then wrong, and the filter absorbs the mismatch into the velocity and the biases. Loosening those noises (0.15 m/s, 0.05 rad, both) lowered the velocity RMS to 0.033 m/s but still fell (11.3 s): a model change is needed, not a tuning.
- **Next (not done):** detect the rolling foot (the WBC's commanded CoP at the sole edge, the foot's kinematic rotation rate) and drop or inflate the flat-sole and rest rows of that foot only while it rolls; check whether the controller should keep the CoP off the edge at speed (the MPC's sole margin 0.85). The 0.2–0.4 m/s gaits are not in the shipped configuration.
- **Tried: rolling-foot handling in the EKF** (`ekf.roll_rate_threshold`, `ekf.roll_lever`; off by default). The sole's angular rate is available in the filter (bias-corrected gyro + leg kinematics); above the threshold the foot's flat-sole rows are dropped and its rest-velocity variance grows by (|ω_foot| · lever)². At 0.4 m/s with clean sensors it restores consistency (threshold 0.3 rad/s: no gated foot, NIS ≤ 22 against 1042) but still falls (13.2 s against 8.6 s; velocity error 0.79 m/s before the fall). Sensor axis, 10 seeds × 30 s: 0.2 m/s 8 / 0 / 2 (against 7 / 1 / 2), 0.3 m/s 1 / 1 / 8 (against 0 / 2 / 8). Not a fix: the remaining failure is the closed loop's sensitivity at this gait to the estimate's errors (RMS 0.03–0.07 m/s), not only the filter's consistency. Open.
- **Where it fails (ablation, 0.4 m/s, EKF with clean sensors, seed 3, 20 s; ground truth substituted per consumer and channel, D-047 tooling):**
  | ground truth for | outcome |
  |---|---|
  | every consumer | walks (as the ground-truth run) |
  | the WBC's orientation only (MPC, contact detection, WBC velocity and rate estimated) | **walks, 0 rejected plans** |
  | the WBC's angular rate only | falls (8.0 s) |
  | the WBC's linear velocity only | falls (6.5 s) |
  | the MPC (all channels) | falls (5.4 s) |
  | contact detection (all channels) | falls (7.4 s) |
  | the WBC (all channels; MPC and WBC then in different frames) | falls (4.0 s) |
  **Superseded by D-058 and D-060 (2026-12-15).** The conclusion first drawn here ("the WBC's use of the estimated tilt is what fails") was wrong in three ways: it rested on one seed with clean sensors (with the sensor axis, true tilt for the WBC alone rescued 1 of 10 seeds at 0.4 m/s); substituting the truth for one consumer makes the MPC and the WBC disagree about the state, which is a disturbance of its own; and the failure was prepared by an MPC reference error that removed the lateral CoP margin on ground truth as well. The single-consumer results are kept as measured.
- **Tooling:** `g1_mpc_sim` reports the ground-truth stance-sole speed and angular rate and the EKF's rolling-foot updates; `robustness_seeds.py --vx`.

**D-053 addendum: allocation-free MPC requests.** A warm MPC request made 207 heap allocations (RTI-1; 409 for RTI-2), 8 per stage derivative evaluation plus 5 per request (test `MpcAllocation`, which locates them with `HC_MALLOC_TRACE_SIZE` backtraces). Sources: Eigen temporaries (two LU solves with dynamic right-hand sides, a difference operand, a strided-row product without `noalias`, a diagonal-scaled triple product) and the gate's sole-state locals. They now use preallocated per-stage buffers holding the same intermediate values; the closed loop stays bitwise identical to `c5ec2b6` (RTI-1, RTI-2, adaptive; serial and 3 threads). After warm-up a request allocates **0** times (now asserted). The latency effect was not measured separately (a few tens of µs expected); the reason is determinism and no allocator contention between pool threads.

**D-053 addendum: the 23.6 ms baseline figure.** The owner's "RTI-2 P99 ≈ 23.6 ms" (D-052) came from five runs at a time on cores 1–5, so it includes contention and a hotter package. Under the D-053 protocol (one run, pinned, interleaved) the same `c5ec2b6` computation gives P99 17.54 ms in lockstep with a cool package (4.97 GHz) and 19.63 ms with a hot one (80–98 °C, 4.82 GHz), and 17.64 ms in realtime with the WBC running. The required 1.5× (23.6 → 16 ms) was therefore partly a load artifact: against the controlled baseline the achieved P99 speed-up is 1.39× in lockstep (17.54 → 12.58 ms) and 1.34× in realtime (17.64 → 13.20 ms), and the 16 ms target is met with 2.8 ms to spare. The remaining floor is HPIPM (two sequential Riccati-based interior-point solves, about 70 % of an RTI-2 request); its warm starting and state reuse were not investigated (part C of the M1 benchmarks closed the mode and tolerance levers).

**D-053 addendum: phase-dependent iteration cost (investigated).** From the realtime timing logs (5 seeds × 60 s, 3 threads): the first iteration of RTI-2 costs P50 4.8 / 4.7 / 4.7 ms and P99 6.5 / 6.6 / 6.6 ms in double support, walking and at contact transitions (stages 0..2 changed); its QP needs P50 8 interior-point iterations in every phase, P99 11 / 12 / 14. The second iteration costs P50 3.8–4.0 ms, P99 5.6 ms. The phase barely changes the cost; the spread is HPIPM's iteration count. The adaptive prediction therefore keeps one estimate (a slowly decaying maximum of measured iterations × 1.25). That estimate is deliberately conservative: under the parallel robustness sweep (6 jobs, serial pool) it refused 2241 of 2465 wanted extra iterations on the held-out set and the arm reproduced RTI-1's five stops (95 / 5 / 0), while alone with 3 threads it walked all five seeds without a rejected plan. Adaptive RTI's outcome stays machine-timing dependent; it is not promoted.

**D-053 addendum: unpinned execution and the lateness bound (measured after review; `bench_results/lat_final/unpinned`, `slowworker`).**
- ~~*Unpinned realtime fails on this hybrid CPU*~~ **(withdrawn: invalid measurement).** The first "unpinned" runs were started by a harness that itself ran under `taskset -c 10`; with no explicit affinity the child and every thread inherited that single E-core. The harness now resets an unpinned child to all CPUs and records `Cpus_allowed_list` per run. **Corrected measurement** (`bench_results/lat_final/unpinned_v2`, five stopped seeds × 60 s, realtime, interleaved with a pinned control): unpinned RTI-2 serial 5 / 0 / 0, request → publication P99 14.86 ms, 13 of 14 744 over 20 ms (activated as late), control tick P99 0.45–0.78 ms, 8 ticks over 1.5 ms; unpinned RTI-2 on 3 threads 5 / 0 / 0, P99 14.79 ms, 3 over 20 ms, but **81** control ticks over 1.5 ms (spinning helpers sharing cores with the control thread); pinned RTI-2 on 3 threads 5 / 0 / 0, P99 11.73 ms, 0 over 20 ms, 0 control ticks over 1.5 ms; unpinned RTI-1 0 / 5 / 0, P99 8.09 ms, 24 control ticks over 1.5 ms. The realtime pool guard (`Realtime.PoolWithoutHelperCpusIsRefused`) is kept for the measured reason: unpinned helpers disturb the control thread.
- *The 10 ms lateness bound was wrong under sustained overload.* With the MPC worker on a slow LP-E core (RTI-1 ≈ 29 ms per request, both seeds 60 s): the baseline, which activates every late policy, stopped safely on both seeds (supervisor nominal); with expiry after 10 ms, seed 133 fell at 2.8 s and seed 184 ended in the joint-hold fallback after 1700 expired policies. A late certified policy is fresher than the one it would replace, and the alternative (the planner-reference recovery) is weaker. The evidence is thin: 2 seeds, one run each, and seed 133's failure under the 10 ms bound comes from its cold-start chain (no policy was ever activated), not from steady lateness. **Revised:** `mpc.max_policy_lateness` defaults to `policy_validity − policy_delay` (0.08 s): a late policy is activated, counted and classified while it can still be sampled; only one that can no longer cover the current time is expired. The mechanism and its test are unchanged (explicit bounds in the test).

**D-053 decision on promotion (revised after the corrected unpinned measurement).** **RTI-2, serial, is the shipped default** (`mpc.iterations = 2`, `mpc.threads = 1`; no machine-specific setting). Both of the owner's requirements are met on this laptop without pinning: robustness 100 / 0 / 0 on every sensor-axis set (held-out, independent, untouched; lockstep), 200 / 200 on the ten axes, the walk matrix unchanged with 0 rejected plans (ground truth and EKF); deadline: request → publication P99 14.9 ms < 16 ms unpinned in realtime with the WBC running, 0.09 % over 20 ms (activated as late, within validity), control tick P99 ≤ 0.78 ms. The pinned 3-thread profile (HANDOVER) lowers P99 to 11.7–13.2 ms with 0–0.01 % over 20 ms and no control tick over 1.5 ms. Test change: the KF counterexample test is pinned to RTI-1, where it was established (RTI-2 rescues the KF on that seed too). Adaptive RTI is not promoted: its outcome depends on machine timing. The Jetson is unmeasured; its default must be decided there.

## D-057 Longer runs, combined disturbances, time-varying IMU biases (2026-12-14)
Owner item 11 (longer robustness experiments, time-varying IMU biases, combined disturbances), on RTI-2 with the EKF (RTI-2 was the shipped default when this was run; it is a profile since the D-053 final decision), lockstep (binaries `opt5_final`, `opt6_biaswalk`; seeds 401+ never used before; `bench_results/long_d057`).
- **Simulator:** time-varying IMU biases as seeded random walks of the gyro and accelerometer biases from their drawn values (`simulation.bias_gyro_walk` [rad/s/√s], `simulation.bias_accel_walk` [m/s²/√s]; own generator, so every other noise sequence is unchanged; test `Simulator.BiasRandomWalkFollowsItsDensityAndTheSeed`).
| experiment | walk / stop / fall | rejected plans | max tilt (runs without a fall) |
|---|---|---|---|
| sensor axis, 300 s, seeds 401–420 | 20 / 0 / 0 | 0 | 0.112 rad |
| combined axis (mass, CoM, friction, torque, delay, noise, biases, solver and touchdown faults), 60 s, seeds 401–450 | 50 / 0 / 0 | 1353 (mostly the injected MPC failures) | 0.117 rad |
| sensor axis + bias random walk at the EKF's own assumed densities (gyro 1e-4 rad/s/√s, accel 1e-3 m/s²/√s), 300 s | 20 / 0 / 0 | 0 | 0.113 rad |
| … at 10× those densities (gyro spread ≈ 17 mrad/s after 300 s), 300 s | 20 / 0 / 0 | 0 | 0.122 rad |
- **Not tested:** bias steps or temperature-like ramps, larger orientation-bias drift (the orientation bias stays constant; the filter does not use the quaternion's tilt), and these at 0.2–0.4 m/s (D-056 open).

**D-053 decision on promotion, final (after the advisor's margin review).** The RTI-2 promotion is **reverted: RTI-1 stays the shipped default**; RTI-2 is a validated profile for the owner to adopt.
- *Robustness:* compared on the same binary (`bench_results/reval_rti1`, `reval_rti2`; corrected 2026-12-15, the first version compared RTI-2 with logs of older binaries): packet faults have the same outcome, final mode and fall at each of the 270 runs (43 falls in both); foot lifts standing identical, walking (D-051 recovery) 15 falls of 48 against 17, but not onset by onset: RTI-2 stands at 4 onsets where RTI-1 falls and falls at 2 where RTI-1 stands (220 N onset 5, 250 N onset 4), so this is no evidence of an improvement; push comparison identical stand/fall outcome for every push, KF and EKF walk matrices identical outcomes with 0 rejected plans, and 100 % on every seed set.
- *Deadline:* serial RTI-2 meets P99 < 16 ms only with about 1 ms of margin (14.8–15.3 ms over five unpinned run sets, worker on a P-core 96–99 % of the time) and misses it with the worker on an E-core (19.5 ms, 0.66 % late). The planned hot-package run started at 58 °C, so no hot measurement exists; the baseline's +12 % between cool and hot would put it near 16.7 ms. The pinned 3-thread profile has 3–4 ms of margin (11.7–13.2 ms, 0–0.01 % late) but needs machine-specific CPUs.
- The owner's rule (promote only if both requirements are satisfied) is therefore met by the pinned profile, not by a portable default. Profiles: `--set mpc.iterations=2` (serial; keep the MPC worker on a P-core) or `--set mpc.iterations=2 --set mpc.threads=3 --set mpc.thread_cpus=5,2 --cpu-rt 3 --cpu-mpc 4` (realtime, this laptop).

## D-058 Faster walking: how estimation errors enter the loop (2026-12-15)
Owner item 2 of 2026-12-15. Tools: `scripts/walk_study.py` (`boundary`, `replay`, `substitute`, `cop`), `g1_mpc_sim --err / --err-replay / --wbc-terms / --sens-csv / --est-error-csv`. Binary `bench_results/tilt/g1_mpc_sim_d58*`, configuration 913eb0d, RTI-2, lockstep, 20 s; noise = the sensor axis (twice the nominal noise, biases).
- **Replication first.** 0.3 m/s: estimated state 2/10, true tilt for the WBC 10/10. 0.4 m/s: 0/10 and 1/10: D-056's conclusion (one seed, clean sensors) did not generalize.
- **Constant-error boundaries on the true state** (every consumer, error pivoting about the stance sole; largest that walks with 3 onsets / first that fails):
  | speed | roll [mrad] | pitch [mrad] | v_x [mm/s] | v_y [mm/s] |
  |---|---|---|---|---|
  | 0.1 | 20 / 30 | 40 / 60 | 150 / 200 | 75 / 100 |
  | 0.2 | 15–20 / 20–30 | 30–60 / 40–80 | 150 / 200 | 50 / 75 |
  | 0.3 | 15 / 20 | 30 / 40 | 100 / 150 | 30 / 50 |
  | 0.4 | **5 / 10** | 20–30 / 30–40 | 100 / 150 | **10 / 20** |
  The lateral direction limits, and roll and v_y limits agree when both are read as a lateral DCM error (h θ and δv/ω): 13–26 mm at 0.1 m/s down to 3–7 mm at 0.4 m/s.
- **Into one consumer only** (0.4 m/s): 2 mrad of roll for the WBC alone or for the MPC alone already fails one of three onsets. The MPC and the WBC must use the same state: an inconsistency is an unmodelled CoM disturbance k_p h θ.
- **Replay of the recorded EKF error** on the true state with encoder noise: 0.3 m/s 8/8 walk although the EKF loop falls 8 of 10 (the fall needs the loop **through** the estimator); 0.4 m/s 0/8 (there the error alone is enough).
- **Substitution for every consumer:** 0.3 m/s: true tilt 10/10, true velocity 8/10, yaw 1/10, joints 2/10. 0.4 m/s: tilt 0/10, velocity 0/10, both 10/10.
- **Where a tilt error enters the WBC** (MATHEMATICS §11, shadow solves at 0.4 m/s, per rad): CoM task −43…−50 m/s², pelvis task −190 rad/s² (its gain), gravity direction ≤ 8, anchors, momentum and wrench references ≤ 3. The response is piecewise linear; the fixed-active-set KKT system predicts it to 1e-9 while no constraint switches (1 mrad) and is off by 60–100 % at 5–15 mrad, where 2–12 active rows change.
- **Earliest deviation** (phase-aligned, 5 σ of the ground-truth run's own step-to-step spread): pelvis pitch and roll, then the lateral DCM, seconds before CoP saturation, vertical motion and torque.
- **Cause, reference side (D-060):** on ground truth at every speed, the shipped one included, the MPC planned the single-support CoP at the sole's inner edge (99 % of single support at 0.1–0.3 m/s), so no lateral ankle authority was left.
- **Cause, estimator side (D-060):** the EKF's roll error is the true rotation of the compliant stance sole, low-passed at 0.4 s: correlation −0.99, whatever sensor noise or bias is switched on or off (roll error rms 4.5–4.7 mrad in all nine cases at 0.4 m/s). CoP offset → sole roll → tilt error → CoM feedback → CoP offset is the loop through the estimator.
- **Also found:** `computeCentroidalMapTimeVariation` (Pinocchio 4.1.0) reads `data.vcom[0]` without computing it, so the WBC's momentum drift used the previous solve's CoM velocity and its solution depended on history. Fixed (`067e097`); no outcome changed in 18 runs. The closed loop is therefore no longer bitwise `c5ec2b6`; the new bitwise reference is `067e097`.
- **Not established:** hardware relevance of the sole-compliance amplitude (MuJoCo's contact softness, 17.5 mrad rms of sole roll at 0.4 m/s); the G1's sole and floor are not characterized.

## D-059 QP warm starting on the central path: protocol fixed before the evaluation (2026-12-15)
Owner item 4 of 2026-12-15. A warm start changes the bits of every plan, so the bitwise criterion of D-053 does not apply. A variant is adopted only if **all** hold; thresholds are not changed afterwards.
1. *Certification unchanged:* the same HPIPM tolerances, the same independent KKT acceptance test on the full QP, the same nonlinear publication gate. A warm-started solve that HPIPM or the KKT test does not accept is solved again cold in the same request and counted; more than 1 in 1000 such re-solves rejects the variant.
2. *Same solution:* against a reference solved to tighter tolerances, the warm-started solution's error is not larger than the cold-started one's (P99, same QPs).
3. *Closed loop:* on seeds 101–200 (60 s) and 201–300 (30 s), RTI-1 and RTI-2, no more stops, falls or rejected plans than the cold start on the same binary.
4. *Latency:* request → publication P99 lower than the cold start's in controlled pinned runs (exclusive machine), for standing, walking and contact transitions.

Chosen on seeds 3–12 and 133 only (the barrier value μ); confirmed on the sets above.

**D-059 latency (2026-12-16; `bench_results/lat66`, as in D-066; warm against cold start, same binary).** Request → publication P50 / P99 / P99.9 [ms], rejected plans in brackets:
| | cold | warm |
|---|---|---|
| walking, sensor noise, RTI-2 pinned (5 840 requests) | 9.4 / 12.7 / 14.3 [0] | 6.0 / **9.4** / **42.4** [**14**] |
| the same, RTI-2 serial | 12.0 / 15.3 / 19.7 [0] | 8.7 / 12.4 / 45.2 [14] |
| the same, RTI-1 serial | 6.2 / 8.0 / 8.9 [4] | 5.1 / 7.8 / 18.1 [7] |
| walking, no noise, RTI-1 serial (5 900) | 5.9 / **7.4** / 8.2 [10] | 5.1 / **8.5** / 10.0 [12] |
| the same, RTI-2 pinned | 8.7 / 11.6 / 12.8 [0] | 6.0 / 9.6 / 11.3 [**20**] |
| standing, RTI-1 serial | 4.7 / 5.9 / 7.0 [0] | 4.1 / 5.5 / 6.2 [0] |
| standing, RTI-2 pinned | 6.3 / 8.5 / 10.1 [0] | 4.8 / 6.3 / 7.4 [0] |
- The median falls by 13 to 36 %, but criterion 4 fails: for walking without noise the P99 of RTI-1 is *higher* with the warm start (8.5 against 7.4 ms). Rare requests take 42 to 49 ms.
- Rejected plans go up, with RTI-2 from none to 14 and 20: criterion 3 fails on these runs already.

**D-059 seed sets and conclusion (2026-12-16; `bench_results/d59_val`; binary and configuration of D-060, whose cold runs are the reference; three of them repeated and identical).**
| set | cold: walk/stop/fall [rejected plans] | warm |
|---|---|---|
| 101–200, 60 s, RTI-1 | 95/5/0 [1969] | 95/5/0 [**2046**] |
| 101–200, 60 s, RTI-2 | 100/0/0 [0] | 100/0/0 [**260**] |
| 201–300, 30 s, RTI-1 | 99/1/0 [899] | 99/1/0 [**937**] |
| 201–300, 30 s, RTI-2 | 100/0/0 [0] | 100/0/0 [**145**] |
- The outcome is the same on every one of the 400 seeds. Criterion 3 (no more rejected plans) fails on all four sets, criterion 4 (lower P99) fails for walking without noise at RTI-1, and rare requests take 42 to 49 ms.
- **Verdict by the rule: rejected.** `mpc.qp_warm_start` stays off. The saving in the median (13 to 36 %) is real, but the solver then ends at points that the publication gate refuses more often, and it is the tail that counts here. Why these plans fail the gate was not investigated. This closes the study.

## D-060 Reference consistency and the estimator's sole model: candidate and protocol, fixed before the evaluation (2026-12-15)
**Candidate C** (chosen on tuning seeds 3–12 only; no gain, no gate threshold and no solver setting changed):
1. `mpc.foothold_input_reference = true`: the LIP input reference states its wrenches at the planned footholds.
2. `mpc.track_com = true`: the MPC's position cost tracks the CoM instead of the pelvis with the standing offset.
3. `ekf.sole_flat_noise = 0.3` rad (was 0.01) and `ekf.accel_noise = 0.1` m/s²/√Hz (was 1.0).

**Arms:** S (shipped references and EKF) and C, on one binary, one configuration directory, same seeds, sensor realizations, plant parameters and fault schedules; RTI-1 and RTI-2; lockstep, EKF.
**Sets:** (a) sensor axis, seeds 101–200, 60 s, 0.1 m/s; (b) sensor axis, seeds 201–300, 30 s, 0.1 m/s; (c) **untouched** seeds 501–600, 30 s, at 0.2, 0.3 and 0.4 m/s (RTI-2; gaits of D-056); (d) the ten axes, untouched seeds 501–520, 12 s, RTI-1; (e) packet faults, foot lifts, pushes and the walk matrix (ground truth and EKF), RTI-1.
**C becomes the shipped configuration only if** on every set it has no more falls and no more stops than S, no new WBC failures, and (e) shows no new fall. Per-seed regressions are reported even if the totals pass. The gate thresholds do not change.

**D-060 results (2026-12-15; binary and configuration `bench_results/d60_frozen`, commit `c726c92`; all sets run for both arms).** Walk / stop / fall, rejected plans in brackets:
| set | S (shipped) | C (candidate) | seed by seed |
|---|---|---|---|
| (a) 101–200, 60 s, RTI-1 | 95 / 5 / 0 [1969] | **100 / 0 / 0** [298] | 5 better, 0 worse |
| (a) RTI-2 | 100 / 0 / 0 [0] | 100 / 0 / 0 [0] | equal |
| (b) 201–300, 30 s, RTI-1 | 99 / 1 / 0 [899] | **100 / 0 / 0** [113] | 1 better, 0 worse |
| (b) RTI-2 | 100 / 0 / 0 [0] | 100 / 0 / 0 [0] | equal |
| (c) untouched 501–600, 0.2 m/s, RTI-2 | 49 / 3 / 48 [1701] | **100 / 0 / 0** [0] | 51 better, 0 worse |
| (c) 0.3 m/s | 6 / 16 / 78 [3423] | **100 / 0 / 0** [0] | 94 better, 0 worse |
| (c) 0.4 m/s | 0 / 5 / 95 [5323] | **100 / 0 / 0** [2] | 100 better, 0 worse |
| (d) ten axes, 501–520, RTI-1 | 200 / 0 / 0 [551] | 199 / **1** / 0 [568] | 0 better, 1 worse (mass axis, seed 501) |
| (e) packet faults, 270 runs | 43 falls | **48** falls | 3 better, 8 worse, all after an escalation; no bridged run fell; outcome classes equal |
| (e) foot lifts, recovery supervisor, 60 runs | 17 falls | 17 falls | 6 better, 6 worse |
| (e) standing pushes, 11 | 5 stand | the same 5 | −50 N: peak CoM deviation 108 against 53 mm |
| (e) walk matrices, truth and EKF, 20 runs | all walk | all walk | – |

Largest CoM error on (a): 53 → 5 mm. WBC failures are isolated single ticks at 0.1 m/s (sets a, b: 7 for S, 10 for C, in 9 million ticks each); at 0.4 m/s C has 52 in 37 of 100 runs (S: 9 208).

**Verdict by the rule fixed beforehand: C does not become the shipped configuration.** "No more stops than S on every set" fails by one run, "no new fall in (e)" fails, and "no new WBC failures" fails literally. The rule is not reinterpreted after the fact.
- *The stop:* seven consecutive RTI-1 plans rejected on the stance residual, then the bounded recovery; RTI-2 walks the same case with 0 rejections.
- *The falls after sensing loss:* the escalation is the same in both arms; the joint hold that follows collapses more often with C (8 new, 3 fixed; ~~a paired difference within chance, p ≈ 0.23~~ wrong, see D-068: with independent seeds C is worse). C sways the CoM further, as the footstep plan asks. Prolonged sensing loss stays unresolved (D-052).
- *The backward push:* it lies at the threshold of the recovery step (D-044): with C the DCM passes the support polygon by 5 mm, the robot takes one step and stands 65 mm away; with S it does not step. Each change alone does the same under RTI-2.
- **What is established:** with C and RTI-2 the robot walks at 0.2–0.4 m/s on noisy, biased sensors on 300 of 300 untouched runs; the shipped references do on 55.
- **Status:** C is a validated *profile* (`mpc.foothold_input_reference`, `mpc.track_com`, `ekf.sole_flat_noise = 0.3`, `ekf.accel_noise = 0.1`), required above 0.1 m/s. Making it the default is the owner's decision.
- **Owner's decision (2026-12-15):** C is the preferred validated high-speed walking profile; it is not promoted to the universal default. RTI-1 with the shipped references stays the portable baseline. The acceptance criteria are not changed retrospectively; the failed ones above stand as failed.

## D-061 WBC priority structure: the torque jitter of the strict hierarchy explained, and a structure without it (2026-12-15; seed validation pending)
Owner item 3 of 2026-12-15. Same task definitions, gains, references and demonstrations; only levels and weights change. Tools: `scripts/wbc_hierarchy_matrix.py` (closed loop, `--shadow`), `g1_sim --shadow`. The two reference controllers (`wbc_weighted.conf`, `wbc.conf`) are unchanged.
- **The formulation is not discontinuous by itself.** On the weighted controller's state trajectory (stepping) the strict hierarchy, solving the same ticks in the shadow, has a per-tick torque-rate P99 of 317 N·m/s (weighted 204). On its own trajectory it has 11 729, and the weighted one solving those states 1 657: the strict hierarchy drives itself into states where its solution is very sensitive.
- **Mechanism** (this replaces D-054's hypothesis). The jumps (> 2 kN·m/s) sit where the top level changes between achievable and unachievable: its residual runs 0.76 → 0.06 → 1e-9 → 0.38 within 20 ms. While the CoM demand is unachievable (CoP saturated), strict priority spends any amount of momentum and posture on the last hundredths of m/s² of it; the posture residual moves between 70 and 150 rad/s². 78 % of the large jumps coincide with an active-set change (13 % of the other ticks). The lower levels are confined to a feasible slice that shrinks to nothing at that boundary.
- **Structures tried** (stepping / single-leg torque-rate P99 [N·m/s]; max CoM error in stepping):
  | structure | stepping | single leg | CoM error | peak τ/limit |
  |---|---|---|---|---|
  | weighted (reference) | 204 | 59 | 7.8 mm | 0.35 |
  | strict (reference) | 12 720 | 8 386 | 33.9 mm | 1.00 |
  | **angular momentum in the top level, w = 0.1; posture and torque strictly below** | **349** | **82** | **5.1 mm** | 0.41 |
  | … w = 1 | 193 | 103 | 17.2 mm | 0.31 |
  | … w = 0.01 / w = 10 | 1 161 / falls | 397 / falls | 11.3 mm / – | 0.92 / – |
  | momentum 0.1 and posture 0.01 in the top level | 124 | 57 | 8.7 mm (squat 8.6 against 1.7) | 0.34 |
  | posture joined to momentum below the top (w 0.01, 0.1, 1) | falls | 2 737–9 293 | – | 1.00 |
  | one QP with finite priority ratios 10 / 100 / 1000 | 165 / falls / falls | 59 / 403 / falls | 7.8 mm / – / – | 0.35 |
- **Why it works:** the unachievable part of the CoM demand is traded against angular momentum inside the top level, so the top level always has a well-conditioned solution and leaves the posture level alone. Posture and torque regularization remain strictly below.
- **Finite ratios are not a general answer:** 100 already fails and 1000 breaks the QP numerically.
- **Under the MPC** (D-060 candidate references, 0.1 and 0.4 m/s, ground truth and EKF, 4 runs each): every structure walks, the strict one included. At 0.1 m/s momentum-in-top (w 0.1) has a lower torque-rate P99 than the weighted WBC (4 606 against 8 064); at 0.4 m/s it needs w = 0.3 (16 489 against 13 717).
- **Pending:** seed sets under the MPC. Until then the weighted WBC stays operational and `wbc.conf` is unchanged.

## D-062 MPC inputs between stages (2026-12-15; off by default, validation pending)
Under the MPC even the weighted WBC has a torque-rate P99 of 8 kN·m/s (204 N·m/s standalone). At policy activations the median rate is 1 347 N·m/s against 60 elsewhere: wrenches, CoM acceleration, momentum rate and reference velocities were held over each 20 ms stage. `mpc.interpolate_inputs` reads them as stage-midpoint values and interpolates linearly between stages of the same contact mode. Away from activations and contact changes the P99 falls from 4 934 to 1 744 (0.1 m/s) and from 10 898 to 3 794 N·m/s (0.4 m/s). The steps at activations (replanning) and at contact changes remain. No filter is applied.

## D-063 Responsive footholds (2026-12-15; off by default, validation pending)
`gait.responsive_footholds`: during a swing the foothold moves by the part of the measured DCM error that the stance ankle cannot remove before touchdown (LIP capturability with the sole's CoP range, per heading axis). Limits: total shift, lateral distance to the stance foot (no crossing), rate, frozen after 80 % of the swing. Motivation: D-058/D-060, the ankle absorbs about 20 mm of lateral DCM error and nothing more. Unit test: with LIP-consistent errors the new plan's DCM matches the measured one to 0–3 mm at touchdown. 

**Pushes while walking** (0.1 s at the pelvis, 12 s runs, candidate C references, RTI-2, ground truth, four onsets over the gait cycle in each of four directions, binary `a15c91f`; runs without a fall or an escalation):
| speed | impulse | fixed footholds | responsive footholds |
|---|---|---|---|
| 0.3 m/s | 10 N s | 4 / 16 (forward only) | **14 / 16** |
| 0.3 m/s | 18 N s | 0 / 16 | 1 / 16 |
| 0.1 m/s | 10 N s | 12 / 16 | 10 / 16 |
| 0.1 m/s | 18 N s | 2 / 16 | 2 / 16 |
| both | 26 and 34 N s | 0 / 32 | 0 / 32 |
- A clear gain at 0.3 m/s; none at 0.1 m/s, where it lost forward (4 to 2) and lateral cases (6 to 4) and gained backward ones (2 to 4). Sixteen runs per cell: the 0.1 m/s difference is within chance, the 0.3 m/s one is not.
- Possible reason at 0.1 m/s, not tested: with 0.6 s of double support the plan's ZMP reaches the new foot late, so the same error needs a shift 2.6 times as large (1.4 times with 0.2 s), and most pushes there fall into the double support, when no foot can move. That points to contact timing rather than to a larger shift.
- **Off by default.** Not a recovery strategy for pushes of 18 N s and more.

## D-064 Joint torques implied by a plan (2026-12-15; diagnostics)
`PlanDynamics` evaluates the rigid-body inverse dynamics along a plan (about 200 µs per plan). At 0.1 m/s the predicted peak torque ratio correlates 0.87–0.89 with the WBC's 20–200 ms later (rms error 4 % of the limit); at 0.4 m/s 0.1–0.2. Not used for any decision.

**D-064 addendum: why the prediction loses correlation at 0.4 m/s (2026-12-15).** Tools: `g1_mpc_sim --torque-attribution`, `scripts/torque_attribution.py`; candidate C references, RTI-2, ground truth, 12 s of walking per speed, one run each. Every prediction error is split exactly into feedback, state deviation, contact-wrench choice, accelerations the WBC is not told, remaining model difference and replanning, by re-solving each tick's WBC in the shadow.
- **The first metric was misleading (correction).** "Not a usable predictor at 0.4 m/s" was drawn from the largest ratio over all joints at the single tick where a new policy is activated. On the same plans, per joint and signed, the correlation is 0.45 at that tick and 0.74 averaged over the stage (all 599 windows; 0.92 at 0.1 m/s).
- **Modelling error is small.** Given the plan's wrenches and accelerations, the WBC's torque at the plan's state matches the plan's inverse dynamics with correlation 0.96 and 2.7 % rms of the limit (0.98 and 1.4 % at 0.1 m/s). A base acceleration that balances the plan's wrenches is slightly better than finite differences (skill 0.45 against 0.42); dropping the joint accelerations is worse at 0.4 m/s (0.31).
- **The WBC applies other contact forces than planned (largest cause).** Without feedback its torque correlates 0.47 with the plan (9.8 % rms); enforcing the plan's wrenches alone gives 0.92 (3.7 %). The wrench task has weight 0.01 against 1000 for the CoM. The error sits in the ankle and hip pitch joints (11 % and 7 %): the fore-aft centre of pressure.
- **Accelerations the WBC is not told (second):** its pelvis and posture tasks have no acceleration reference although the plan implies one; adding them gives 0.96.
- **Feedback reduces the error** (share −0.39 at 0.4 m/s): it restores part of the planned motion.
- **Timing: no misalignment of time stamps.** Away from contact changes the actual torque lags the plan by 36 ms at 0.4 m/s (12 ms at 0.1), but the solution given wrenches and accelerations by −2 ms: the lag is the feedback producing what the feed-forward did not ask for.
- **Contact transitions:** windows within 30 ms of a contact change are 20 % of all at 0.4 m/s and carry 57 % of the squared error (11 % and 64 % at 0.1 m/s). **Replanning** explains nothing 30 ms ahead and 14–18 % at 110 ms.
- **Limits:** the enforced-wrench solutions are infeasible in 69 % of the double-support ticks at 0.4 m/s, so the split by wrench and acceleration covers 415 of 599 windows, mostly single support; one run per speed.
- **Consequence (not done):** the WBC's contact-wrench weight and missing acceleration references are a planner–WBC consistency question; changing them changes the closed loop and needs its own validation.

## D-065 Integration accuracy of the MPC's dynamics (2026-12-15; comparison only, nothing changed)
Plans of closed-loop walking integrated again with explicit Euler (the OCP's), the explicit midpoint rule and RK4 on the manifold; reference: RK4 with 32 substeps (`g1_mpc_sim --integration-study`). Worst stage of a plan, median over 90 plans:
| speed | method | angular momentum/m [1e-3 m²/s] | base position [mm] | base orientation [mrad] | orientation after the horizon [mrad] |
|---|---|---|---|---|---|
| 0.1 m/s | Euler / midpoint | 0.47 / 0.034 | 0.42 / 0.003 | 0.87 / 0.032 | 58 / 4.0 |
| 0.4 m/s | Euler / midpoint | 1.23 / 0.080 | 0.86 / 0.011 | 2.2 / 0.11 | 172 / 12 |
- Euler's truncation error per stage is of the order of, or above, the gate's defect tolerances (1, 0.5, 1 in these units). The gate measures consistency with the OCP's own Euler step and cannot see it.
- CoM velocity and joints are integrated exactly (their rates are constant over a stage).
- **Not adopted:** the midpoint rule needs a second evaluation (with derivatives) per stage, and evaluating the stance rows at the midpoint velocity would couple wrenches and joint velocities in the equalities that the projection eliminates. Whether it improves the closed loop was not tested.

## D-066 Structure-exploiting integration of the centroidal dynamics: protocol fixed before the closed-loop evaluation (2026-12-15)
Owner request of 2026-12-15, started after the D-060 validation was complete. Derivation: MATHEMATICS §10a. Methods: Euler (default, code path unchanged), midpoint, analytic (closed forms, rotation by Euler), hybrid (closed forms, rotation by the Lie-group midpoint rule); `mpc.integrator`. Only the dynamics rows change; cost, bounds, cones, stance and swing rows, gate and thresholds are the same.

**Closed-loop protocol.** Four arms on one binary, references and EKF of the D-060 profile, sensor axis (twice the nominal noise, biases), lockstep, fresh seeds 601–650: (A) 0.1 m/s, RTI-1, 30 s; (B) 0.3 m/s, RTI-1, 20 s; (C) 0.4 m/s, RTI-2, 30 s; (D) 0.5 m/s, RTI-2, 20 s, a speed at which the profile is not validated (one exploratory EKF run with Euler fell); (E) pushes of 10 N s at 0.3 m/s, RTI-2, ground truth, 4 directions × 8 onsets.
**Latency:** request → publication, realtime with the WBC, exclusive machine, interleaved, RTI-1 and RTI-2, the pinned 3-thread profile and serial.
**A method replaces Euler in the profile only if** it has no more falls and no more stops than Euler on A, B and C, is not worse on D and E together, and its RTI-2 P99 in the pinned profile stays below 16 ms. Differences are reported with exact paired tests. No setting is tuned between arms.

**D-066 closed-loop results (2026-12-15; binary and configuration `bench_results/d66_frozen`, commit fc61d57; 800 walking runs, 128 push runs).** Walk / stop / fall, rejected plans in brackets:
| set (seeds 601–650) | Euler | midpoint | analytic | hybrid |
|---|---|---|---|---|
| A 0.1 m/s, RTI-1 | 50/0/0 [61] | 50/0/0 [70] | 50/0/0 [57] | 50/0/0 [69] |
| B 0.3 m/s, RTI-1 | 50/0/0 [1374] | 50/0/0 [1670] | 49/**1**/0 [1859] | 50/0/0 [1694] |
| C 0.4 m/s, RTI-2 | 50/0/0 [2] | 50/0/0 [1] | 50/0/0 [6] | 50/0/0 [1] |
| D 0.5 m/s, RTI-2 (stress) | 12/2/36 [2092] | 14/3/33 [2130] | 17/6/27 [2215] | 11/5/34 [2267] |
| E pushes 10 N s, 0.3 m/s: survived of 32 | 12 | 14 | 15 | 14 |
| D + E against Euler, paired: worse / better | – | 6 / 10 (p 0.45) | 4 / 12 (p 0.08) | 8 / 9 (p 1.00) |

- **By the rule:** the analytic step is out (a stop at 0.3 m/s, seed 630, where Euler has none). Midpoint and hybrid pass A, B and C and are not worse on D and E; their latency condition is open.
- **What the results do not show:** a benefit. At every validated speed all integrators walk; at 0.5 m/s and under pushes the differences are within chance (the smallest p, 0.04 for the analytic step's falls on D alone, is one of several comparisons and not evidence). An integration error 60 times smaller over the horizon does not change the closed loop, because the plan is replaced every 20 ms and the WBC tracks its first 20 to 40 ms.
- With RTI-1 the more accurate steps cause *more* rejected plans at 0.3 m/s (1670 to 1859 against 1374): their dynamics are more nonlinear, so one SQP iteration leaves a larger defect.
- **0.5 m/s is not a walking speed of this controller** with any integrator (22 to 34 % of the runs walk). The cause is not the integration and has not been found.
- **Conditioning:** the hybrid's solve uses the locked rotational inertia about the CoM: condition number at most 10.5, smallest eigenvalue 0.33 kg m² over 2000 postures across the joint ranges, against 99 for the 6 × 6 centroidal block of Euler and midpoint. Both are harmless in double precision.

**D-066 latency and conclusion (2026-12-16; `bench_results/lat66`, protocol of D-053: one process at a time on an otherwise idle laptop, realtime with the WBC, profile C references, sensor axis, seeds 651–653, 40 s each, arms interleaved, about 5 840 warm requests per arm; no thermal throttling).** Request → publication [ms]:
| | Euler | midpoint | analytic | hybrid |
|---|---|---|---|---|
| RTI-2, pinned on 3 threads: P50 / P99 / max | 9.4 / **12.7** / 17.3 | 10.2 / **13.8** / 28.3 | 9.3 / **12.4** / 14.7 | 9.5 / **12.3** / 14.8 |
| RTI-2, serial | 12.0 / 15.3 / 28.7 | 14.1 / 17.8 / 23.8 | 11.8 / 14.7 / 23.7 | 12.6 / 15.6 / 27.6 |
| RTI-1, serial | 6.2 / 8.0 / 20.9 | 7.3 / 9.0 / 10.5 | 6.2 / 8.0 / 19.0 | 6.6 / 8.4 / 22.8 |
| RTI-1, pinned | 4.9 / 6.7 / 10.1 | 5.3 / 7.1 / 17.8 | 5.0 / 6.6 / 8.2 | 5.1 / 6.8 / 8.7 |
- **The rule, applied as written:** the analytic step is out (one stop at 0.3 m/s). Midpoint and hybrid meet every condition: no more falls and stops than Euler on A, B and C, not worse on D and E together, RTI-2 P99 in the pinned profile below 16 ms.
- **Conclusion: Euler stays, also in profile C.** The rule says when a method *may* replace Euler; it does not make a benefit out of none. No set shows one, and with RTI-1 the more accurate steps have more rejected plans. The hybrid step is the one to take if a later change (longer horizon, larger momenta, longer stages) makes the integration error matter: the most accurate one, at no measurable cost in latency. It remains available as `mpc.integrator = hybrid`, off.
- This closes the integration study.

## D-067 Hardware interface: architecture, dependency, and what has been checked (2026-12-15; simulation only)
Owner request of 2026-12-15: begin M12 for laptop-based deployment, validated against simulation before any actuation. **Nothing has been connected to a robot or a Jetson.** The owner asked for this after the numerical experiments and the freeze of a deployment configuration; the SDK-free layer was started in parallel with the last experiments. The launch gate (`--hardware --i-understand`, configuration hash, PLAN §13) is not built and waits for that freeze.

**Dependency: Unitree SDK2** (`HC_WITH_SDK2`, off by default, preset `release-sdk2`). Needed because the robot speaks CycloneDDS with Unitree's IDL types. The vendor ships unversioned binaries installed in `/usr/local`, so `cmake/UnitreeSdk2.cmake` pins them by SHA-256 against commit 21d0a3b (libunitree_sdk2, the bundled CycloneDDS 0.10.2 C and C++ libraries, the two message headers) and refuses anything else. x86_64 only. Control libraries and benchmark programs do not link it.

**Libraries**
| library | contains | cannot |
|---|---|---|
| `humanoid_hw` | message images, checksum, slots by joint name, state decoding, command certifier | open a network connection |
| `humanoid_hw_observer` | subscription to `rt/lowstate` | send a motor command (no LowCmd code in it; DDS discovery does announce the participant) |
| `humanoid_hw_command` | `LowCmdChannel`, `DdsRobotIO`, the simulated robot's side | use any interface but `lo`; use DDS domain 0, the robot's. No flag, variable or build option lifts this. |

- *Correction:* the message of commit 7cec555 can be read as if domain 0 were allowed; it is refused, like every interface but loopback.

**Command path.** The control thread packs and stamps a command and hands it over through a triple buffer; a writer thread owns the certifier and the publisher and certifies immediately before the DDS write. The certifier judges the packed bytes, shares no code with the controllers or the safety supervisor, never repairs a command, and latches: a fault becomes damping until an explicit re-arm. It checks checksum, header, padding and reserved fields (zero), slots, finite values, position, velocity, gain and torque envelopes, the torque change between commands, tilt, the age of the command and the age of the state.
- *Found in review, fixed before use:* the first version (7cec555) took the state from another thread without synchronization, accepted a state stream that repeats one message, measured the writer's rhythm instead of the command's age (a dead control thread's last command would have passed forever), and ignored padding, which is not transmitted and would have broken the checksum at the receiver.

**Checked**
- Checksum: against integer polynomial division (which reproduces the published check value of CRC-32/MPEG-2), and checksum plus field layout against Unitree's own Python SDK on patterned messages (`scripts/hw_crc_vectors.py`); field offsets against the SDK's C++ messages.
- Loopback DDS: messages arrive byte for byte. A control thread that stops, a state stream that stops, repeats one message or loses its orientation: damping on the robot's side after 10–12 ms (limit 10 ms), and it stays.
- Slots: the 23 names and numbers are those of the enumerations in Unitree's C++ example and Python SDK (parsed, not retyped). Joint axes of the URDF and the MJCF are identical.
- Semantics, through the message images and against Pinocchio (`test_hw_semantics`): every joint reads as the model's joint of that name; a torque on one joint at a time accelerates the robot as forward dynamics says (relative error 2e-6) and is reported with the same sign; τ = τ_ff + kp (q* − q) + kd (q̇* − q̇); quaternion (w, x, y, z), gyro in base axes, accelerometer +g upward at rest. This ties the interface to the *model's* conventions. Whether the robot has the same zero positions, directions and IMU frame can only be read from the robot.
- The whole test suite (2026-12-15, -O2 with assertions, SDK2 parts included): 254 of 254 pass. Built without debug information, because the dev preset's compilers need more memory (5.5 GB each) than was free.
- ThreadSanitizer: the triple buffer, worker pool and realtime tests without a report (3 timing-dependent ones skipped, as always there); `DdsRobotIO` (receive, control and writer threads): five reports, all between the SDK's own threads while a reader is being set up, none on our data. The SDK's libraries are not instrumented, so this is weaker evidence than for our own code.
- 200 000 corrupted commands with valid checksums: 47 975 harmless ones passed, the others became damping, none left the envelope.

**The controller over DDS against a simulated robot** (two processes, real time, loopback; `g1_dds_plant`, `g1_dds_control`, `scripts/hw_sim_matrix.py`). The controller program links no simulator and has no ground truth: the estimator starts from the encoders and the IMU with the soles on z = 0. 14 scenarios behave as expected: standing and walking at 0.1 m/s with and without sensor noise, 0.3 m/s with profile C and RTI-2, a 10 N s push, a 6 ms gap in the states; damping within 8–10 ms for a state stream that stops, freezes or is corrupt and for a control thread that stops or stalls for 30 ms; a torque envelope that is too small stops the robot; another `mode_machine` never starts. Unitree's Python SDK, listening in a third process, found no checksum error in 5 103 states and 5 721 commands (`scripts/hw_python_listener.py`).

*Found by running in real time, and fixed:*
- **Two clocks.** The robot publishes at 500 Hz on its clock, the controller ticked at 500 Hz on its own. When the phases meet, jitter makes the tick read some states twice and miss others: every second packet counted as bad, and after 50 in half a second the supervisor declared a healthy link lost and held the joints. The tick now runs on the arrival of a state (1.5 to 3 ms after the previous one). The supervisor's limits are unchanged. This would have happened on the robot.
  - *This first correction was itself wrong (found 2026-12-15 by counting ticks, not by any scenario failing):* the window depended on the previous tick, so after one late state the next, punctual one was refused and the loop waited for the timeout. 0.7 to 1.1 % of the control periods were skipped on an idle machine, 2 to 5 % with pinned threads, 5 to 26 % with pinned threads under load. The robot walked all the same, and every "pass" of the scenario matrix up to commit da6cf29 was given in spite of it.
  - *Now:* `TickPacer` (unit-tested on synthetic arrivals with jitter, loss, bursts, stalls and an hour at ±300 ppm). Every tick belongs to a slot of the arrival schedule, never to the previous tick; a used state is not used again; slots gone by are skipped, not caught up. Controller time is the schedule itself, on the same clock as the observations and the supervisor, so the two cannot drift apart.
  - *Measured from the robot's side* (commands received against states sent, `scripts/hw_timing_report.py`): 500.08 Hz and 0.000 % missing commands over 13 s of walking; with the robot's clock 300 ppm slow or fast, 0.003 and 0.000 % over 58 s, |controller time − host time| ≤ 1.2 ms throughout.
- **A race in the writer thread:** the clock was read before the newest command was taken, so a command written in between looked as if it came from the future and was refused, with damping as the result.
- **Missed ticks were run back to back** with the controller's time lagging the observations; they are now skipped.
- **The SDK's CycloneDDS aborts now and then when a subscription is closed while messages arrive** (assertion in `EntityDelegate::prevent_callbacks`). Subscriptions are silenced, never closed, until the process ends.
- *The first version of the matrix passed a walking run in which the robot stood still;* walking scenarios now also require half the commanded distance and a supervisor that stays in nominal operation.

**Pushes over DDS.** A forward push of 10 N s while standing, with sensor noise and biases, felled 3 of 5 runs over DDS. It is the controller's own limit, not the link's: in lockstep simulation without any delay the same seeds and five more give 5 falls in 10 (0 in 10 for a lateral push), and 4, 1 and 1 in 10 with 1, 2 and 3 ms of delay each way. The single noise-free push in the scenario matrix says little about robustness.

**Scheduling stalls on a busy laptop:** ~~with eight simulations beside it, 8 of 22 nominal runs ended in damping; real-time priority needed~~ The observation stands, the explanation was a guess; the cause is established in D-070.

**Open design question (owner):** the certifier answers a lost link with damping at once and latches. The safety supervisor alone would hold the joints from double support, which in simulation keeps the robot standing in some cases (D-052, D-068). Damping is the conservative choice on a gantry and makes a free-standing robot fall; it is not a recovery strategy.

**Not known, not assumed:** whether the firmware checks the checksum and what it does on a mismatch; what it does when commands stop; the unit and rate of `tick`; the robot's revision (`mode_machine`); ankle torque limits in PR mode; `tau_est` quality. The certifier's torque envelope is a fraction of the URDF's limits because the motors' own limits are not known.

## D-068 Sensor outages, paired seed by seed: protocol fixed before the runs (2026-12-15)
**Correction to D-060.** "A paired difference within chance, p ≈ 0.23" is not valid. The eleven discordant runs are not independent: the packet-fault runs have no sensor noise, and `corrupt_6`, `outage_50ms` and `delay_12ms` end in the same loss of the link at the same onsets (5.20, 5.30 and 5.80 s account for eight of the eleven). Nor would p ≈ 0.23 have shown that C is as safe as S. What those runs show is a list: regressions (S stands, C falls) `corrupt_6` and `outage_50ms` at 5.20 and 5.30 s, `delay_12ms` at 5.30 s, `intermittent_3` at 4.90, 5.00 and 6.10 s; improvements `corrupt_6` and `outage_50ms` at 5.80 s, `intermittent_3` at 5.50 s; none while standing.

**Experiment.** Arms S and C as in D-060 (same frozen binary and configuration, RTI-1); 0.1 m/s; sensor axis (twice the nominal noise, biases); untouched seeds 701–720; a 50 ms outage started at every 0.1 s of one gait cycle (4.2–6.3 s, 22 onsets); 10 s runs; 880 runs (`scripts/outage_paired.py`). The seed is the independent unit; onsets of a seed share everything before the fault.
**Reported:** regressions and improvements separately, by onset, with the time from the onset to the fall; the difference in the share of falls with a 95 % interval from a bootstrap over seeds, and a sign-flip test over seeds. **No equivalence is claimed whatever the result:** no margin of acceptable extra falls was agreed beforehand, so an interval containing zero only says how large a difference cannot be excluded.

**Results (2026-12-15; `bench_results/d68_outage`, 880 runs).** Every outage ended in an escalation, as intended.
| | S (shipped) | C (profile) |
|---|---|---|
| falls of 440 | 249 | 274 |
| falls in both arms | 236 | 236 |
| **regressions** (S stands, C falls) | | **38**, on all 20 seeds |
| **improvements** (S falls, C stands) | | **13**, on 10 seeds |
- **C is worse:** +5.7 percentage points of falls, 95 % interval +3.6 to +7.7 (bootstrap over seeds), sign-flip test p = 0.001. D-060's "within chance" was wrong.
- **Where:** 29 of the 38 regressions start at two onsets, 4.70 s (14 of 20 seeds) and 5.80 s (15 of 20), one step apart, just after a foot has touched down. The others are at 5.20 (3), 5.90 (1) and 6.30 s (5). The improvements are spread over 5.00 to 6.30 s. Falls in the regressions come 1.7 to 3.2 s after the onset (median 2.0): the joint hold collapses, the escalation itself is the same.
- **Where nothing changes:** an outage in single support (4.2–4.6 and 5.3–5.7 s) fells every run of both arms; at 4.80 and 4.90 s, well into double support, no run of either arm falls.
- **Likely mechanism (one seed examined, 703 at 4.70 s; not yet tested further):** 25 to 40 ms after touchdown the new foot carries 6 of 298 N with C and 190 of 299 N with S, whose reference moves the CoM toward the new foot earlier (CoM 25 mm closer to it). The supervisor chooses the joint hold because both feet are in the contact set; with C the robot still stands on one foot, and a frozen posture tips over.
- **Consequence:** profile C keeps a known, measured disadvantage after a loss of the sensors, confined to the first moments of double support. Prolonged sensing loss stays unresolved in both arms (57 and 62 % falls). The deployment configuration uses S. A hold that waits for load on both feet, or a load transfer before the hold, is not developed here; `safety.min_support_fraction` (D-052) would choose damping instead, which does not keep the robot up either.

## D-069 Planner–WBC consistency (2026-12-15; branch `exp/mpc-wbc-consistency`; nothing taken over)
The full record is in this file on the branch. Tried: the plan's pelvis and joint accelerations as feed-forward; 10 to 1000 times the weight on the planned contact wrenches; the WBC's own feedback added to the wrench reference, so that a strong wrench task would not work against it. Hard constraints were not touched.
- **Evaluated on untouched seeds by a rule fixed beforehand: the feed-forward is rejected.** No difference at 0.1 to 0.4 m/s (150 of 150 in both arms), but 0 of 50 against 12 of 50 walks at 0.5 m/s, 19 against 22 of 32 pushes survived at 0.1 m/s, and a squared torque-prediction error lower by 13 to 20 % at 0.4 m/s (half was required) and *higher* by about 60 % at 0.1 m/s.
- **Exploration only:** a stronger wrench task (weight 0.1 to 1, plan alone) predicts slightly better without visible cost; with the feedback in the reference it causes WBC failures; weight 10 falls.
- **A tool error, corrected:** `scripts/torque_attribution.py` compared controllers on different time windows; it now reports all windows as well.
- **Conclusion so far:** plan and WBC can be made to agree better, but nothing tried improves what the robot does.

## D-070 Deployment preparation: the cause of the stalls, a defect of laptop_v1, and the interface review (2026-12-16)
Owner request of 2026-12-16: a reliable laptop deployment before any further research. Acceptance criteria: `docs/DEPLOYMENT_ACCEPTANCE.md` (fixed before the runs); state: `docs/DEPLOYMENT_READINESS.md`.

**Stalls: cause established by varying one kind of load at a time** (`scripts/hw_stall_study.py`; walking at 0.1 m/s over DDS, 20 s runs, interleaved; delays attributed to a stage and a thread from the logs of both sides; `bench_results/d67/stall_screen`, `stall_cause`):
| load beside the controller | runs ending in damping | missing commands | CPU pressure¹ |
|---|---|---|---|
| none; machine heated for 60 s before | 0 of 11 | ≤ 0.01 % | 0.2 % |
| memory filled to 1.8 GB available; the controller's memory squeezed to 60 % | 0 of 5 | ≤ 0.03 % | 0.2 % |
| 6 processes allocating 400 MB in a loop; 8 simulations restarted in a loop | 2 of 6, both by laptop_v1's torque-step defect (below), not by a delay | 0 % before | 0.2–0.4 % |
| 8 busy loops (half the CPUs) | 0 of 3 | ≤ 0.06 % | 0.1 % |
| 4 loops of simulation starts (model compilation on all cores) | 1 of 7 | 1.9–2.8 % | 3–6 % |
| **16 busy loops (all CPUs)** | **5 of 7** | 1–89 % | 5–15 % |
| … with the controller's memory locked (`mlockall`) | 3 of 4 | 4–89 % | 8–16 % |
| … with control, MPC and writer threads pinned | 4 of 4 | 4–98 % | 7–15 % |
| … with the load kept off CPUs 1, 3, 4, 5 | 1 of 4 | 0.5–21 % | – |
| … pinned, and the load kept off those CPUs | 0 of 4 | 0.9–1.6 % | – |

¹ share of the run in which some task waited for a CPU (`/proc/pressure/cpu`, some).
- **It is competition for the CPU.** Tested: 8 busy loops pass, 16 (one per CPU) fail; where between the two it begins was not measured, and the evening on which the stalls were first seen had a load of about 12. Of the long control ticks under 16 loops 99 % coincide with a preemption; not one delay of any run coincides with a major page fault.
- **It is not memory, swapping or heat, as far as tested,** which had been my suspicion: down to 1.8 GB available (1.0 to 1.2 GB beside eight simulations, three runs) and with the controller's own memory limited to 60 % (two runs, 1 700 and 4 600 pages read back) no delay coincided with a major page fault. Less free memory than that was not tried. The laptop swaps heavily (compressed swap, swappiness 180), but the controller uses 89 MB and kept it. Locking memory changes nothing; `--mlock` exists and is not needed.
- **Pinning alone makes it worse:** a pinned thread cannot leave a CPU that the load uses too.
- **Remedy without privileges:** the controller does not start while tasks wait for a CPU more than 2 % of the last 10 s, and the operating condition is a laptop without other heavy programs. An overload that begins later ends in damping by the watchdogs.
- **Real-time priority** would address exactly this cause (the controller could not be preempted by ordinary tasks). It needs a privileged setting (`RLIMIT_RTPRIO`), is untested, and is the owner's decision; it is not needed for a laptop that does nothing else.

**laptop_v1 stops normal walking.** Its certifier allows a joint's predicted torque to change by at most 1.0 times the joint's limit between two commands. In lockstep simulation with the certifier watching (`scripts/certifier_margin.py`, 80 one-minute runs of its own tasks) that is exceeded in 7 of 40 walking runs, by 1.00 to 1.04 times, at the ankle roll and waist yaw joints; never in stepping, sideways, turning or standing (10 runs each). The torques themselves stay below 0.88 of their limits. The value came from a peak of 0.89 in 27 short runs, which is too little for a rare event.
- **`laptop_v2` on fresh seeds** (1301 onwards; 120 min walking, 20 min each of the other tasks): the torque change never exceeds 1.10 times a limit (allowed 1.5), but one sideways run is stopped for another reason of the same kind: the right knee needs 78 N m for 18 ms in an otherwise ordinary step, 9 % above its limit of 72. The torque limits too come from 27 short runs.
- `laptop_v1` is not changed (it is frozen) and is judged as it is. `laptop_v2` differs in this one number (1.5) and is judged beside it. **Widening a command envelope is the owner's decision.**

**Sanitizers (2026-12-16).** ThreadSanitizer over the triple buffer, worker pool, realtime scheduler and `DdsRobotIO` with its pacing: five reports, all between the SDK's own threads while a reader is set up. Address sanitizer over eight test programs (hardware interface, supervisor, estimator): first four reports of a read before a block in Pinocchio's destructor; the cause is Eigen, which lays out memory differently when compiled with this sanitizer while the prebuilt Pinocchio library does not. With one layout for both (`EIGEN_MALLOC_ALREADY_ALIGNED=1`) there is none. Undefined-behaviour sanitizer over the same programs: none.

**The read-only tool, found in the final review:** its guided joint test crashed when no state was acceptable, which is what a robot of the other revision gives, the most likely surprise of the first session. It now refuses with the reason, reads the joints from the raw message, and the operator starts and repeats each joint. Tested with another revision, another ankle mode, a corrupt stream and a robot that falls silent in the middle.

**Interface review, gaps found and closed:** a closed terminal or output pipe ended the controller without damping (SIGHUP, SIGPIPE); a writer thread hanging inside DDS went unnoticed; refused DDS writes were ignored; motor fault codes were only reported (now: no arming, and damping while one is active); any upright posture was accepted at the start (now: standing posture within 0.10 rad, tilt below 0.10 rad, joints still, no fault code); the rate of the state stream was judged on its first messages, which can arrive in a burst.

## D-071 What the recordings of the robot change: message stream, IMU frame, velocity offsets (2026-12-16)
Owner request of 2026-12-16: hardware-calibrated preparation on the baseline `laptop_v2`, offline. Recordings: `docs/HARDWARE_FINDINGS.md`. RTI-1, weighted WBC, Euler integration and the architecture are unchanged.

### Protocol of the estimator validation (written before the runs)
- **Object:** `deployment/laptop_v2`, estimator settings unchanged; lockstep simulation, 60 s per run, the certifier watching (`scripts/certifier_margin.py`).
- **Seeds 2001 onwards,** not used for anything before: walking 0.1 m/s 50 seeds; standing, stepping in place, sideways 0.05 m/s, turning 0.2 rad/s 20 seeds each.
- **Sensor errors** (`scripts/sensor_profiles.py`): `acceptance` (the one used until now, as the control); `rest` (as measured on the robot at rest, a lower bound); `hardware` (the larger noise of both, the measured biases, the frame offset, velocity offsets); `hardware_b` (the frame offset attributed to the quaternion instead of the raw readings: the recordings cannot tell which of the two frames is the pelvis's). `rest` and both `hardware` profiles with 1 ms of observation delay (age of the newest state on the robot's stream).
- **Criteria,** those of N1, N5 and N6 in `docs/DEPLOYMENT_ACCEPTANCE.md`: no fall, the supervisor nominal at the end, the task done. Every run has to pass. Stops by the certifier are reported per profile.
- **Beyond the measured values,** reported and not judged: encoder zero offsets of 5, 10 and 15 mrad (standard deviation per joint), because the zeros of most joints are unchecked and the ankle rolls went 13 to 24 mrad beyond the model's range; standing and walking, 20 seeds each.

### Results of the estimator validation (2026-12-16; `bench_results/d71/seeds`, 640 runs of 60 s; binary built from f33263b with the changes committed as 358c5b8, difference and SHA-256 beside it)
| sensor errors | runs | falls | refused by the certifier | supervisor nominal | task not done (N6) | stopped early at step 4² | orientation error, median / largest [mrad] | velocity error RMS [m/s] | drift in 60 s, median / largest [m] |
|---|---|---|---|---|---|---|---|---|---|
| `acceptance` (until now) | 130 | 0 | 0 | all | **4** (3 walking, 1 sideways) | 5 | 14 / 21 | 0.025 | 0.03 / 0.07 |
| `hardware` | 130 | 0 | 0 | all | **1** (walking) | 3 | 14 / 21 | 0.026 | 0.11 / 0.26 |
| `hardware_b` | 130 | 0 | 0 | all | **1** (walking) | 4 | 21 / 37 | 0.026 | 0.11 / 0.26 |
| `rest` | 130 | 0 | 0 | all | 0 | 0 | 15 / 19 | 0.010 | 0.11 / 0.24 |
| `hardware`, zeros 5 mrad¹ | 40 | 0 | 0 | all | 2 walking | 2 | 19 / 37 | 0.026 | 0.12 / 0.25 |
| `hardware`, zeros 10 mrad¹ | 40 | **4** walking | 6 walking | 36 | 2 | | 30 / 69 | 0.027 | |
| `hardware`, zeros 15 mrad¹ | 40 | **9** walking | 11 walking | 31 | 4 | | 37 / 167 | 0.029 | |

¹ standing and walking only, not judged. ² includes stepping and turning, where N6 asks for 4 steps and does not notice. Orientation and drift of the walking runs.
- **Verdict by the criteria fixed beforehand: FAIL for `acceptance`, `hardware` and `hardware_b`,** because walks end early (next section); on falls, refusals and the supervisor every profile passes. The sensor errors measured on the robot make none of this worse. They cost position drift (four times as much, from the velocity offsets of the joints) and nothing else that was measured.
- **It does not matter for falls which frame of the IMU is the pelvis's;** with the quaternion off (`hardware_b`) the orientation error is 7 mrad larger.
- **Joint zeros are the sensor error that fells the robot.** With 10 mrad per joint 4 of 20 walks fall, with 15 mrad 9 of 20; standing survives both. The acceptance runs use 2 mrad. On the robot most zeros are unchecked, and the left ankle roll reached −257 and +286 mrad against a range of ±262: a shift of about 15 mrad, or a soft stop pushed by hand. **The zeros of the leg joints have to be measured against both stops before the robot stands with this controller.**

### Message stream and control schedule
**Measured** (`docs/HARDWARE_FINDINGS.md`): 1 052.6 messages per second, 1 000 with a new tick, gaps between those up to 3.2 ms. The program expected one state per 2 ms, or a multiple of that rate, and would have refused to start.

**Counting ticks instead of messages would have removed the refusal but not the problem.** The recorded arrival times, replayed through the existing `TickPacer`, which starts a control tick on the arrival of a state:
| control ticks on the recorded stream (10 min at rest / 9 min guided test) | following the arrivals (until now) | own clock (now) |
|---|---|---|
| time between ticks, P1 to P99 | 1.0 to 3.1 ms | 2.00 ms |
| longest | 3.5 ms | 2.6 ms, plus the wake-up delay |
| ticks without a state of their own slot / without an unused state | 0.7, 0.8 % / 0 | none |
| age of the state used: median, P99, largest | 0, 0, 2.5 ms | 0.5, 1.7, 2.0 ms |

**Decision.** `choosePacing` picks the schedule from the *usable* states per second, those whose tick advanced and that passed every check: one per 2 ms (± 2 %): follow the arrivals, as decided in D-067, whose reason (two clocks drifting through each other) holds for such a stream; 900 per second or more: ticks every 2 ms of the laptop's clock on the newest state, waiting up to 1 ms for one if none has come since the last tick; anything else: no start. (The waiting was added after a trial of the acceptance scenarios: without it, a tick that woke up 1.6 ms late was followed 0.5 ms later by another one on the same state, which criterion N7 forbids.) The price is a state 0.5 ms older in the median. No filter, limit or watchdog changed: a message that repeats a tick is still rejected, states keep their receive time, the watchdogs still act at 10 ms.
- **Not chosen:** using the messages that repeat a tick. They do carry new data, but then "the tick does not advance" would no longer show a frozen sender.
- **The simulated robot** sends the same way with `--robot-stream`; recorded with the same read-only program: 1 052.5 messages per second, 5.00 % repeated and 0.016 % skipped ticks (robot: 5.01 and 0.015), interval P1 to P99 0.50 to 1.40 ms (robot: 0.66 to 1.23; the loopback adds its own jitter).
- Unchanged to the last bit: lockstep simulation with the options that existed before (56 of 59 columns; the other three are measured computing times and differ between any two runs).

### The controller sometimes stops walking at the 4th step: found here, present before
Not a fall and not a safety stop: the gait is stopped by the controller's own bounded recovery (D-041) and the robot stands. Found because the seed tool now checks the distance walked. **The runs of D-070 had it as well** (walking: 2 of 40 for `laptop_v1`, 3 of 120 for `laptop_v2`) **and the report then did not say so:** it looked at falls and refusals only.
- **What is known.** In all eight cases examined (three gaits, two sensor profiles) seven plans in a row are rejected, from 5.66 to 5.78 s, for dynamics defects and stance residuals at the stage of the 4th touchdown. One step takes 1.104 s in effect, the plan's grid is 20 ms, so the touchdown moves 4 ms per step against the grid and the pattern repeats every five steps; without any sensor error the largest residuals are at steps 4 and 9 too. No case stopped at another step.
- **Likely, not proven:** the single SQP iteration per plan (RTI-1) does not settle after the touchdown has changed its stage, until the foot is down.
- **A first check that proves little:** with one extra iteration after a rejected plan (`mpc.adaptive_iterations = 1`, D-052, off), or with the gait started 4 or 10 ms later, all seven cases walk on. They were selected because they failed, and almost any change would avoid an event of 2 %.
- **Test, fixed before its runs:** seeds 2301 to 2400, walking 0.1 m/s, 15 s, profile `hardware`, 1 ms observation delay; `laptop_v2` as it is against the same with `mpc.adaptive_iterations = 1`. Counted: runs that stop early, falls, refusals by the certifier. Whether the option is taken over is the owner's decision: it adds computing time after a rejection, and RTI-1 is the agreed baseline.
- **Result (2026-12-16, `bench_results/d71/step4`):** as it is 3 of 100 walks stop early (seeds 2317, 2331, 2364, at step 4 again); with the extra iteration none; no falls and no refusals in either. Three against none is not proof (exact test on the discordant pairs, p = 0.25).
- **Second block, fixed now and judged by itself:** seeds 2401 to 2700, otherwise the same.
- **Result of the second block (2026-12-17, `bench_results/d71/step4b`): as it is 9 of 300 walks stop early, all at step 4; with the extra iteration none** (exact test on the discordant pairs, p = 0.004). No falls in either; the certifier refuses 2 runs as it is (feed-forward torque), none with the extra iteration.
- **What the option costs:** extra iterations in 18 to 42 of 2 950 plans per minute of walking (29 of them after a rejection, 13 at a contact change in the busiest run), and only if the end-to-end deadline of the request leaves room (D-053); computing time in real time has not been measured with it.
- **Not taken over: RTI-1 is the baseline the owner fixed.** Proposal to the owner: `mpc.adaptive_iterations = 1` as a new deployment, with the acceptance repeated.
- **Cause found (2026-12-17), and fixed without the extra iteration.** The plan samples the gait at the middle of each 20 ms stage. A
  touchdown is planned one gait cycle (1.100 s) after the last measured one, which lies on the 2 ms grid of the control ticks; when
  that one fell 10 ms after the 20 ms grid (in all eight cases examined at 4.670 s), the next one lies exactly on a stage midpoint,
  and round-off decided anew in every plan whether that stage was already stance: the touchdown moved between 5.76 and 5.78 s from
  one plan to the next, and RTI-1 could not follow. Seen in the logged plans (seed 2013: stage of the touchdown alternating; seed
  2014: fixed). **Fix:** the stage is sampled 1 us after its midpoint (`stageSampleTime`, `humanoid_mpc/centroidal_mpc.hpp`), so a
  change exactly on a midpoint counts from that stage in every plan. A test reproduces the round-off with the plain midpoint (13
  of 400 changes assigned to two stages) and shows none with the offset. RTI-1, the gate and every threshold unchanged.
- **Result on the same 400 seeds (2301 to 2700, pure RTI-1, `bench_results/d71/fix4`): early stops 12 before, 0 after;** no falls;
  refusals by the certifier 2 before, 1 after. 185 of the 400 runs end exactly as before (no tie in them); the others differ
  because a tie changed their course somewhere.
- **The extra iteration (`mpc.adaptive_iterations`) is not needed for this and stays off.**

## D-072 Motor limits: the official sources disagree; candidate `laptop_v3` (2026-12-16)
Full comparison, measured use and the questions to Unitree: `docs/MOTOR_LIMITS.md`.
- **Finding.** Unitree lowered the ankles in `unitree_ros` from 50 N m, 37 rad/s to 35 N m, 30 rad/s on 2025-03-27. This project's model is from `unitree_rl_gym`, which never took that over. `laptop_v2` therefore plans and certifies with ankle torques above Unitree's present limit, and uses them: up to 39.5 N m in normal simulated operation.
- **Decision.** `laptop_v2` is frozen and stays the baseline the owner named. `laptop_v3` is the same controller with Unitree's newer URDF and the certifier's ankle pitch limit at 35 N m: only lower limits (tested). It behaves the same in 80 paired minutes; its certifier stops one more run. **Recommended for hardware; the owner decides.**
- **Not changed:** armature and friction (Unitree publishes values that differ from our assumption, D-025), the coupled ankle limit, and no limit was raised.

## D-073 Toward the first command: stage 2a, controller ownership, joint-zero tolerances (2026-12-17)
Owner request of 2026-12-17: complete the offline preparation for physical deployment; no connection, actuation, release of the
robot's controller, privileged change or removal of the loopback restriction. Procedure: `docs/HARDWARE_COMMISSIONING.md`.

**Stage 2a program** (`apps/g1_stage2a_damping.cpp`, `humanoid_hw/damping_session.hpp`): damping only, independent of the locomotion
controller; silence as the safe state (unlike the certifier, where damping is the fallback); a state table; a code typed by the
operator in a terminal, no bypass; duration at most 120 s; kd from Unitree's own example (1, knees 2), capped at Unitree's passive
value 3. Loopback only. Criteria `docs/STAGE2A_ACCEPTANCE.md`; judged by the simulated robot's witness log.
- Found while writing the tests: (a) the robot's normal repeated ticks would have aborted it on the real robot within
  milliseconds (a repeated tick is not a fault; a frozen stream is caught by the age of the newest usable state); (b) its rate
  count included the partial 100 ms bucket and read 900 instead of 1000; (c) the simulated hanging robot fell freely within each
  step (the base was reset, not carried); now a support force holds it. All three fixed before any matrix run.

**Controller ownership** (`docs/CONTROLLER_OWNERSHIP.md`, `apps/g1_hw_ownership.cpp`): sources separated (SDK, Unitree's deployment
code, observed, community, unknown). The query client registers CheckMode only; the SDK refuses every other call before sending
(code 3103), tested against a simulated motion_switcher that counts calls (none of release, select, silence arrived).

**Joint-zero tolerances** (simulation, walking 0.1 m/s, 30 s, profile `hardware`, seeds 2801 to 2815, fixed offsets on top of the
random 2 mrad; `bench_results/d73/zeros`):
| offset of 10 mrad | falls of 15 |
|---|---|
| hip pitch, hip roll, knee, ankle pitch: same on both legs (+ and −) or opposite | 0 in every case |
| ankle roll, opposite on the two legs | 0 |
| **ankle roll, the same on both legs** | **7 (+) and 8 (−)** |

| ankle roll, the same on both legs | 3 mrad | 5 mrad | 7 mrad | 10 mrad |
|---|---|---|---|---|
| falls of 30 (+ and −) | 0 | 0 | 1 | 15 |
| refused by the certifier, of 30 | 1 | 1 | 10 | 23 |
- **The one zero that matters is the common offset of the two ankle rolls; tolerance in simulation about 5 mrad.** Mechanism
  likely, not verified: the controller keeps the soles flat by the ankle roll readings, and a common offset tilts both soles the
  same way, which the estimator's flat-sole rows and the narrow sole (±21 mm usable) do not survive.
- **On the robot** (stops by hand, D-071 findings): this common offset is −0.7 to +3.2 mrad by three pairs of stops, assuming
  mirror-symmetric ankles. Inside the tolerance, **with little margin**; the standing session (stage 1b) measures it directly.
- Ankle pitch and hips, unchecked on the robot, tolerate 10 mrad here: their uncertainty does not block.

**Third acceptance and the second real-time block (2026-12-17; `bench_results/d73`):**
- `laptop_v2` and `laptop_v3`, 134 runs each: 127 pass, 3 notes (SIGKILL), 4 fail: `every_3rd_missing` 3 of 3 in each (see the
  amendment; `sparse_stream` passes 6 of 6), `cpu_load` 1 of 3 in v2 (laptop hiccup), `memory_pressure` 1 of 3 in v3 (swapping,
  never released). Old robot (one state per 2 ms) 7 of 7; terminal ends 15 of 15.
- Memory churn, 20 runs: 5 over the MPC limit (16.1 to 16.3 ms), 1 fall. **Every MPC request ran on the E-cores (6 to 13):
  computing 12.8 ms median against 6.3 ms on a P-core in normal walking.** The fall: the receive thread 11.4 ms late, the
  watchdog damped; 11 180 page faults in the system during the run, **but none of its 86 delays over 2 ms coincided with a page
  fault in the delayed thread** (18 with a preemption). My first explanation, swapping, is not supported by this instrument; the
  cause is open.
- **MPC on the P-cores (`--mpc-cpus 0-5`), an open experiment:** MPC P99 12.3 to 13.2 ms under churn (10 runs) and 8.4 to 12.2 ms
  in the load and normal scenarios. But under churn 9 of those 10 runs failed N7 (0.14 to 0.36 % of the commands lost on the way;
  the one unrestricted run too), and every start that followed a restricted churn run was refused by the CPU check (11 of 11),
  none that followed an unrestricted one: possibly the effect of restriction seen in D-070 (a thread kept on busy CPUs). Not
  recommended. Needs interleaved arms with pauses for the 10 s average to decay, judged on N3, N4, N7 and N8.
- **Stage-2a matrix, first run: 5 of 72 failed**: the foreign controller of the simulated robot was visible as a writer from its
  start (a test fault); a command decided before a 30 ms freeze was sent after it (a real gap: now the time is checked again right
  before the send); a normal end lasted 6.000092 s (no allowance for delivery time in the criterion, kept as a failure). **After
  the fixes: 69 of 69.**
- **Start refused under memory pressure** (Linux pressure stall information, more than 2 % of the last 10 s): added beside the
  CPU check after the two runs that failed beside swapping. **Unverified:** nothing shows that it would have refused either run;
  at rest with 10 GB in swap it read 0.00. Its bound is not calibrated.
- **`sparse_stream` with 5 ms of silence left 66 % of the ticks without a new state, not a third** (my estimate was wrong; the tick
  rule gives 65 %). Changed to 4 ms (34 %) before its rerun.
- **The lockstep statistics of D-071 (falls, refusals, early stops) predate the stage-sampling fix,** which changes the course of
  about half the runs. To be rerun with the fixed binary.
- **Sanitizers not run on the new code:** the laptop had 3 to 4 GB free; a sanitized compile of a Pinocchio-heavy file needs more.
- **The D-071 protocol again, with the fixed binary (`b9095b0`; same seeds, profile `hardware`; `bench_results/d73/seeds_fixed`):**
  130 one-minute runs, 0 falls, 0 refusals by the certifier, 0 early stops, every task done, supervisor nominal at the end of
  every run. Before the fix the same seeds had 3 runs stopped at step 4. 24 of 130 runs end exactly as before.
- **Suite at `c0b3876`:** 282 of 282 tests with assertions.
- **Fourth acceptance, the current version (`c0b3876`; `bench_results/d73/final_*`): FAIL.** `laptop_v2` 127 of 134, `laptop_v3`
  126 of 134. The 7 + 8 failures: `every_3rd_missing` 3 + 3 (obsolete, criterion kept); the 10-minute walk of each refused at its
  start by the memory check (stalls 8.7 % and 2.4 %; the laptop was swapping with the owner's programs open); one `allocation_churn`
  run in v3 at MPC P99 16.0 ms. The corrected `sparse_stream` (4 ms of silence) passes 6 of 6, the supervisor acting after 278 to
  314 ms (D-070's every-third-state case: 0.30 s). The 10-minute walks, repeated half an hour later on the same frozen binaries,
  passed; by the rules they do not replace the refused runs.
- **Consequence for operation:** the new memory check refused two starts in a row that the laptop could have run, which is what it
  is for while the laptop swaps. The deployment laptop has to run without large programs open; with them, the checks refuse, and
  when they do not, a run can fail (D-073, the fall of the churn study).


## D-074 The robot build: two programs that can command the robot, behind a launch gate (2026-12-18)
**Owner's permission of 2026-12-18:** build hardware-capable versions of the damping program and of the controller, each behind
a start lock, only for use with the robot in its support, reviewed by the owner before the first run. Not a permission to run
them; the stage order of `docs/HARDWARE_COMMISSIONING.md` stands (2a, the command-loss test, 2b, 3, 4, 5). Review branch
`hw/robot-network-build`; the merge is the owner's.

**Decision.** A CMake option `HC_ROBOT_NETWORK` (preset `robot`, `build/robot`), off everywhere else. Two permission types
(`humanoid_hw/launch_gate.hpp`): `RobotNetwork` (checked before DDS: domain 0, an interface up with an address in
192.168.123.0/24; allows the CheckMode query only) and `RobotLink` (allows commands; granted only with the stage-2a ownership
conditions holding and the operator's confirmation). Their factories exist only in the robot build. Without a permission every
transmitting class is loopback-only, as before. Both programs: `--hardware --interface`, `--rehearsal` (the same path on
loopback, for tests), `--dry-run` (the gate to READY, no writer ever). The writer is created only at the confirmation. The
controller adds its start conditions to the gate and refuses configuration overrides, fault injection, `--mpc-cpus` and runs over
120 s. The ownership observations moved, unchanged, from the 2a program into `OwnershipMonitor`; the conditions into
`ownershipNotOk`; the simulated services into their own library, which no commanding program links.

**Why this shape.** Reviewable: the boundary is a type, greppable, and absent from default builds (checked with `nm`). Testable:
the rehearsal runs the robot path against the simulated robot; the refusals of `--hardware` are tested only with interfaces that
do not exist or with `lo`, so that nothing in the tests ever joins the robot's network.

**Known limits, for the owner (not changed here; each change needs its own acceptance):** the controller cannot start from a limp
robot (no posture stage); the fallback is a joint hold at kp 300; on a second writer during a run it sends about 1 s of damping
before it ends; the mode is not asked again during a run; no torque cap exists (`--torque-fraction` is refused with a
deployment; an earlier statement of mine that it caps torques was wrong). Acceptance criteria and results: `docs/ROBOT_BUILD.md`.

## D-075 Stages 2b and 3, and the supported start: a posture stage and a handover in one process (2026-12-18)
**Owner's permission of 2026-12-18 (second):** develop stage 2b and 3 software behind the launch gate on `hw/robot-network-build`
for review before physical use; a controlled handover to the main controller; investigate the kp = 300 fallback and competing
publishers without deciding the physical behaviour; laptop_v3 stays the commissioning candidate; validate the sequence in
simulation. Still not authorized: any robot connection, command, release, mode change or hardware experiment.

**Built.** `g1_posture` (third program that can command the robot; posture stage and single-joint tests),
`g1_dds_control --supported-start` (the posture stage through the controller's own writer, GROUND, shadow, READY, HANDOVER,
blend), the pure parts `humanoid_hw/posture.hpp` and `handover.hpp`, `blendCommands` (exactly torque-weighted), the simulated
robot's hoist, command-loss models, applied foreign commands and logs, the lockstep harness `g1_commissioning_sim`.

**Decisions, with the evidence that forced them:**
- **One process, one writer for the handover.** Two programs would leave the motors without commands for seconds (the
  controller's gate refuses while another writer exists); loopback hides that only because the simulated robot holds the last
  command.
- **The controller takes over only while the feet carry 50 to 90 % of the weight.** Experiment (lockstep, the elastic hoist,
  sensor profile `hardware`): with the hoist carrying 73 to 100 % the controller's plans no longer fit (no support force in its
  model), the policy goes stale, the supervisor falls back to its kp 300 hold, the blend fails (4 of 4); with 21 to 46 % on
  the hoist it stands (4 of 4); lowered further, the posture stage alone cannot balance the robot. READY requires the feet's
  share estimated from the knees' torques (+0.8 N m hanging, -7.0 N m standing; within about 5 % of the true share in
  simulation). The operator lowers the support until the display shows 50 to 90 %, then GROUND, HANDOVER, then slack.
- **Posture gains: knees 150, ankle pitch 80, ankle roll 60, hip pitch 100, elbows 30** (others as first written): the PD hold's
  steady error is load / kp; feet free gravity asks at most 4.0 N m (hips), standing 7.0 N m (knees) and 3.7 N m (ankles); these
  gains keep every joint within 0.05 rad, inside the controller's 0.10. First values for simulation: stage 2b sets them.
- **The reference waits only for a growing error** (a steady gravity error stopped it for good); **the torque-rate check compares
  this tick's command with the last at the same measured state** (the measured noise tripped the plain one); **settled and the
  estimator's readiness are judged on low-passed signals** (0.04 rad/s of speed noise, the IMU frame's 18 mrad offset).
- **The hoist in simulation is an assumption:** elastic (3 kN/m), attached above the centre of mass; the lab's support is unknown.
  Joint friction 0.3 N m and damping 0.5 N m s/rad are assumptions until stages 2a and 2b.

**Defects found by the matrices and fixed** (each before the acceptance runs): the posture loop and stage 2a caught up after a
delay (bursts of commands); the end sequence let the last command age into a certifier fault; per-tick allocation and printing
in the supported start's control loop; the judges' reading of the gain ramp (kp 0 counts as damping) and of discovery that
precedes another writer's first message.

**Items 4 and 5, evaluated, not decided:** `scripts/fallback_eval.py` (the hold with frozen feedforward, `safety.hold_feedforward`,
off everywhere) and `scripts/conflict_eval.py` (silence instead of damping, `--on-conflict silence`, loopback only). Results:
`docs/ROBOT_BUILD.md`.
