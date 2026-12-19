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
**Status:** done on the laptop.
- **No winner on synthetic data** (D-018, after a fairness review and reruns).
- **Owner decision 2026-12-12:** O1 is the baseline, O2 the experimental performance candidate, O3 the reference. Decide on the minimal G1 centroidal standing problem, which starts now (M2/M3 model work).
- **Latency target not assessed.** Laptop only; the Jetson is unmeasured.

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
- **O2 is 2.4–2.9× faster per tick with a fixed schedule,** but its plans violate inequalities by 2e-3…0.16. After contact-schedule changes its steps are truncated to 1e-5…1e-3 and its plans are not usable.
- **Pendulum kick:** gated O2 RTI-10 matches O1 RTI-2's outcome at 1.6× lower P99.
- **O1 RTI-1 plans:** dynamics defects of 3e-4 (fixed) to 0.6 (moving schedule).
- **O3** violates the hard limits by large margins.

### Bugs found and fixed in this round
- Soft-slack multipliers of removed inactive rows: λ_s = z, not 0.
- The relaxed-barrier decorator cleared masks in place, which leaked into the next evaluation (found by the FD test).
- O2 kept stale slacks and duals for sides reactivated later.
- O2's absolute Newton-step check sat below the rounding floor as λ/s grew. It is now relative to the term magnitude (the NLP test stays absolute).
- Bench bugs: an HPIPM iteration cap below the requested `iter_max`, which invalidated the first synthetic run (discarded, documented); an unscaled x0 perturbation (the 7.9 %).

### Open
- ~~G1 standing comparison~~: done (section below).
- Elastic recovery into `src/` (prototype only).
- NLP-level convergence on the poorly conditioned family (no option converges to the absolute tolerances).
- Jetson: inspection, build, all benchmarks.

## M2 (partial) and M6 (partial, PLAN numbering) — G1 model, contact wrench cone, kinematic-centroidal OCP; G1 solver comparison (2026-12-12/13)
**Status:**
- Model, cone and centroidal OCP are implemented and tested.
- The G1 O1/O2/O3 comparison is done on the laptop (D-020, D-021).
- **Solver decision:** D-021 accepted 2026-12-13. The primary MPC solver is O1 with full-step RTI-1. Priorities are in D-022.
- M2's Pinocchio–MuJoCo agreement and the Jetson measurements are not done.

### Implemented (tested; 80 tests pass)
- **`model::RobotModel`:**
  - loads G1 rev_1_0 and asserts nq 30, nv 29, 23 joints;
  - sole frames at (0.035, 0, −0.035) in `ankle_roll_link`;
  - URDF limits;
  - a flat-sole standing posture;
  - quaternion converters (xyzw ↔ wxyz).
- **`contact::rectangleWrenchCone`:** 16 rows. It is sound over 20 000 samples and complete in 300/300 ProxQP feasibility checks.
- **`mpc::CentroidalOcp`:**
  - x = (h/m, q), u = (two 6D sole wrenches, 23 joint velocities);
  - Euler dynamics with v_b from an LU of A_b;
  - stabilized stance rows, a swing vertical-velocity row, swing-wrench and joint-velocity boxes, hard joint-position boxes;
  - Gauss–Newton cost with swing-foot pose tracking;
  - analytic derivatives checked by finite differences on the manifold;
  - the momentum rate checked against Pinocchio ABA with external forces.
- **`bench_g1_standing`:**
  - cold start, closed loop (quiet, pushes, step), part D diagnosis, part R push-tick trace, parallel evaluation;
  - one publication gate in physical units for every option.

### Errors found and fixed in this round
- **Judge** (`soleState`): it reused one Jacobian for both feet, and `getFrameJacobian` fills only the support-chain columns. The first closed-loop run was discarded.
- **Judge gate:** it tested sole velocity, but the stance rows are stabilized (J v = −K_c e). It rejected converged plans and the fallback compounded the error (D-020 amendment 1).
- **Missing swing-foot tracking cost (PLAN §4):** the swing sole wandered 126 mm and landed 43 mm off its anchor.
- **O3 transplanted barrier weights** were mis-scaled for this cost, moving even exact standing 144 N off equilibrium. A rescaled variant was added.

### Findings (laptop; BENCHMARKS.md "G1 standing comparison")
- **O1 full-step RTI-1:** 0 rejections over 525 ticks; P99 ≤ 12.0 ms.
- **O2** is lost at the recoverable pushes: 239–265 warm iterations are needed to reach a publishable plan. Under the keep policy, 10 iterations recover the y push at a P99 of 46.5 ms.
- **The rescaled O3** is lost at the pushes under re-seeding (cone violation > 1 N in RTI). Under the keep policy, full steps recover the x push.
- **Caveat:** solve time is not fed back to the plant.
- **The x +0.6 m/s push needs a step,** which is a physical limit (ProxQP-confirmed infeasible).
- **Derivative evaluation is 34–59 % of the tick.** It speeds up 3.13× on 4 threads (measured).

### Open
- **Heap allocations in `CentroidalOcp::evaluate`:** 411 per tick. Not allocation-free.
- **O1 cold-start** stationarity plateau at 5.6e-6.
- **M2 Pinocchio–MuJoCo agreement test**; the MuJoCo plant needs the WBC (M4/M5).
- **μ = 0.4 sensitivity** (D-019), not run.
- **Jetson:** inspection, build, benchmarks. The P99 < 16 ms target is not yet assessable.

## Repository restructuring (2026-12-13, D-023)
- **Change:** the module layout and naming now follow legged_control (`humanoid_` prefix, one CMake project).
  - `humanoid_optimization`: the former `src/ocp` and `src/qp`;
  - `humanoid_model`, `humanoid_contact`;
  - `humanoid_interface`: CentroidalOcp;
  - `humanoid_examples/humanoid_g1/description`.
- **Structural only.** The same 80 tests pass; both presets and all benchmarks build.

## M2 — Robot model validation (2026-12-13; model side complete)
**Done.** `humanoid_mujoco` (MuJoCo model loading, Pinocchio ↔ MuJoCo `StateMap`) and `test_model_agreement` (7 tests). They cover:
- joint, actuator and body mapping by name;
- limits;
- converter round trips and the free-joint velocity convention;
- per-body inertial parameters;
- FK;
- CoM;
- M, b and gravity;
- centroidal momentum;
- actuator torque signs;
- forward dynamics;
- IMU frames;
- sole frame against the foot spheres.

**Results:** all within tolerances set from the MJCF's printed precision (BENCHMARKS "M2", D-024). One explained discrepancy: 1 g moved from pelvis to torso in the MJCF. 87 tests pass.

**Hardware side, not done:**
- slot map against the SDK enum;
- real joint directions and offsets, torque signs and IMU axes;
- mode_machine.

These are M11/M12 by design.

**Next:** M3, the MuJoCo runtime.

## M3 — MuJoCo simulation runtime (2026-12-13; done)
**Done**
- **`humanoid_common`** (canonical types, `RobotIO`, motor law, configuration files).
- **`humanoid_mujoco::Simulator`:**
  - deterministic lockstep, headless;
  - motor-law emulation per 1 ms physics step;
  - command and observation delays;
  - seeded sensor noise;
  - IMU, encoders, torque;
  - ground truth with foot contact wrenches;
  - pushes;
  - reset;
  - plant overrides for armature, damping, friction, timestep and integrator;
  - qpos log.
- **`MujocoRobotIO`.**
- **`apps/g1_sim`:** standalone launcher, 46–50× real time.
- **`tools/replay.py`:** optional offscreen video and frames, or a viewer.
- **Armature assumption (D-025):** shared by the plant and the controllers.

**Tests** (`test_simulator`, 9; `test_config`, 4; 101 in total, all passing):
- determinism (bitwise logs);
- motor law and saturation;
- exact delays;
- IMU, encoder and torque conventions, including that MuJoCo adds no MJCF noise;
- PD standing, with ground force = m g;
- reset and simulated time;
- external wrench impulse;
- plant overrides by name;
- RobotIO adapter.

**Acceptance (PLAN M3):**
- direct MuJoCo RobotIO ✓;
- bitwise-identical logs ✓;
- headless with optional visualization ✓;
- motor emulation and hardware-equivalent sensors ✓;
- ≥ 5× real time ✓ (46×);
- PD standing ✓.

**Not done:** a live C++ viewer (needs GL development packages; D-027).

**Next:** M4, the weighted and hierarchical WBC.

## M4 — Whole-body controller (2026-12-13; demonstrations complete on ground truth; corrected)
**Done:** the WBC core, tasks and demos described in the M4 entries above.

**Final results:** BENCHMARKS "M4 final, revision 2" (D-031).
- **Weighted** (the operational baseline):
  - all 7 demos with 0 failures, including 30 s of stepping in place with 8 counted touchdowns;
  - no non-foot plant contact anywhere;
  - every tested push recovered, with 0 solver failures.
- **Hierarchical:**
  - all 7 demos with 0 failures and 0 non-foot contacts;
  - but stepping shows 0.22 rad pelvis excursions, and a 10 N·s backward push makes it fall (open).

**Corrections recorded**
- **Earlier hierarchical demos:** the arms struck the body. This was unmeasured, so the earlier "no non-foot contact" claim was false.
- **Earlier weighted stepping:** it never stepped (touchdowns were not counted).
- **Lateral-push contacts:** the upper arm hit the torso, which had a 0.05 rad clearance; fixed by 0.2 rad arm abduction.
- **Weighted push failures:** these were numerical HPIPM BALANCE stalls; fixed by the ROBUST mode.

**Tests:** 117 pass, including `test_wbc_closed_loop` (MuJoCo, ground truth).

**Open**
- **Hierarchical:** stepping orientation excursions and the backward-push fall.
- **WBC heap allocations** not measured. Note: a failure assigns a 19-character reason string, which may allocate.
- **One-tick plant consistency test.**
- **Contact-consistency demotion retry** (MATHEMATICS §11).
- **Ground-truth state only** (M5).

## M6/M7 — planning, MPC runner, MPC + WBC (2026-12-13; in progress)
**Done**
- `humanoid_planning` GaitPlanner, with tests.
- `humanoid_mpc`: CentroidalMpc (O1 full-step RTI-1), the one publication gate, and the time-indexed policy with an allocation-free sampler. Tests include the MPC/WBC convention check against Pinocchio's dynamics.
- `CentroidalOcp`: per-stage footholds and 3D swing targets.
- `MpcWbcController` (lockstep) and `apps/g1_mpc_sim`.
- **Shadow mode is consistent.** Closed-loop standing on MPC plans is stable at policy delays of 6–20 ms (`test_wbc_closed_loop` covers 20 ms).

**Open**
- ~~**Small-delay instability:** delays of 0–2 ms diverge in standing; cause unknown.~~ **Cause found (D-036):** re-anchoring the WBC position and velocity references at activation. The realtime scheduler activates at t0 + 20 ms.
- **MPC stepping and walking (M9) work on ground truth** with the LIP reference (D-033). This includes dynamic stepping in place, walking forward, backward and laterally, turning (heading about 75 % of the command) and stopping; 0 WBC failures in every run.
- **Remaining:**
  - estimated state (M5);
  - asynchronous execution (M8);
  - small-delay instability;
  - turning accuracy;
  - speeds beyond the 0.15 m stride limit;
  - robustness sweeps (M11).
- **WBC-only stepping works** (M4 demos).

## M5 — State estimation (2026-12-13; done for the baseline)
**Done:** `humanoid_estimation::KinematicKf` (D-034, MATHEMATICS §12), using encoders, IMU, kinematics and the controller's contact set; no force sensors.
- **Tests:** IMU conventions, and the WBC squat on the estimate.
- **Apps:** `g1_sim` and `g1_mpc_sim` take `--estimator kf`. Errors against ground truth are reported for evaluation only.
- **On the estimate:** all WBC demos and all MPC walking runs, including with sensor noise.

**Open**
- Invariant EKF (only if needed).
- Terrain height.
- Contact confidence.
- Joint-torque (`tau_est`) study.

## Safety supervisor (2026-12-13)
**Done:** `humanoid_safety` (D-035, MATHEMATICS §13).
- Fault-injection tests.
- In the loop of both apps by default (`--no-safety` to disable).
- NaN fault injection in `g1_mpc_sim` (`--inject-nan T`).

**Open**
- A hardware-justified torque-rate limit.
- Fallback validation.
- Ankle PR-mode limits.

## M8 — Asynchronous execution (2026-12-13; allocation on contact-mode changes resolved by D-045, see the review section below)
**Done (D-036, D-038)**
- **Realtime scheduler:** MPC worker thread, triple buffers, fixed-delay activation, deadline and drop counters.
- **TSan preset;** `test_realtime`; `test_rt_allocation` (0 allocations per steady tick).
- **30 s realtime stand and walking runs.**
- **Worker-stall fault test.**
- **0 allocations on steady and handoff ticks.**

**Open**
- **Allocation on contact-mode changes:** 129–262 per run. This breaks the "0 RT allocations" criterion.
- Jetson timing (needs authorization).
- RT priority, affinity and CPU isolation (need approval).

## M11 — Robustness (2026-12-13; smoke subset, superseded by D-046 below)
**Done:** one-seed sweep over plant friction 0.4 / 0.6 / 1.0, command delay 2 / 4 ms, and KF with sensor noise. Every cell passes (BENCHMARKS "M11 subset").

**Open**
- ≥ 50 seeds per axis.
- Mass and CoM errors.
- Torque-limit reduction.
- Solver-failure injection rates.
- Push recovery with stepping (D-037).

## Review of 94a2b95: ten findings (2026-12-13)
An independent source review raised ten findings. Each was reproduced or verified first, then fixed with the smallest change, tested, measured and committed separately (D-039 … D-046).

| # | finding | state | commit | decision |
|---|---|---|---|---|
| 1 | Hierarchical WBC regularization bias | quantified, claim corrected; refinement available (off) | dcebce9 | D-039 |
| 7 | WBC output certification | fixed (NaN certified before) | dcebce9 | D-039 |
| 3 | Validation before estimation and control | fixed (ControlLoop checkpoints) | a8d1d9a | D-040 |
| 6 | Estimator time stamps, checks, gating, confidence | fixed | a8d1d9a | D-040 |
| 2 | MPC publication gate | fixed; physical defect thresholds; bounded recovery | 205beaf, 4ee8561 | D-041 |
| 5 | Asynchronous warm start | fixed (elapsed-time shift, exact drop counts) | a1eaffd | D-042 |
| 4 | Contact-mode mismatch | fixed (bounded adaptation, kinematic contact loss) | 198e343 | D-043 |
| 10 | Recovery stepping | implemented; **M7 1.5× not met** (backward +19 % only) | c5af9ea | D-044 |
| 8 | Real-time allocations | fixed (0 in the complete operational tick) | 56bb205 | D-045 |
| 9 | Multi-seed robustness | 10 axes, 50 seeds, 12 s and 30 s. A late-touchdown detection fix. **The sensor-bias axis fails** (open) | (last three commits) | D-046 |

- **M8** is now complete in simulation: 0 RT allocations, including contact transitions.
- **M11** now has multi-seed results (D-046):
  - PLAN's axes pass (≥ 98 % walk);
  - the added sensor-bias axis does not: 74 % walk and 10 of 50 falls at 30 s. Gyro and IMU-orientation biases together make the pelvis pitch diverge. Mechanism not identified; [C]/[S].
- **Re-checked on the final code:** the D-043 and D-044 results; the walk matrix; the "Final state" logs (regenerated).
- **Owner decisions left open:**
  - whether a single invalid sensor packet should latch Damping (D-040);
  - whether a joint driven beyond its limit by an external force should give Damping in single support (D-043);
  - the video release.

## Owner decisions of 2026-12-13: IMU-bias failure, estimator, observation faults (2026-12-14)
| item | state | commit | decision |
|---|---|---|---|
| IMU-bias failure (D-046 open [C]/[S]) | **diagnosed**. The gyro bias enters the KF's foot-at-rest velocity row (−R(b × fk), 3.8 mm/s for 5 mrad/s); base and feet drift together, unseen by the gate. Standing references were fixed in that frame: **standing on the KF falls under a 5 mrad/s roll or pitch rate bias alone** (new). Walking re-anchors and shows 3–5× amplified offsets. The IMU orientation offset reaches the controller's tilt (1.5–3×). Not the MPC formulation: the phantom momentum is harmless (oracle) | a938b4a (tools) | D-047 |
| Bias-aware estimator | **ErrorStateEkf** (21 states, flat-sole and heading rows, analytic Jacobians, observability stated), behind the new `StateEstimator` interface; KF kept as the baseline | fd961d3 | D-048 |
| Standing drift | **common-mode standing re-anchor** (τ 1 s): a 3.8 mm/s estimate drift no longer tips the standing robot; 300 s stands stay upright | fd961d3 | D-049 |
| Invalid sensor packets | **bridged within 10 ms and 20 % bad packets, escalated beyond.** All short fault kinds bridged at every gait phase; outages escalate in 8 ms (joint hold in double support) | 6b64c4a | D-050 |

- **Sensor axis** (2× noise + constant biases), identical seeds and parameters:
  - KF: 37 / 5 / 8 (walk / stop / fall) at 30 s;
  - **EKF: 50 / 0 / 0 at 30 s, and 95 / 5 / 0 on 100 held-out seeds at 60 s.**
  - The 5 held-out stops come from a gate-margin burst at a touchdown that stops the gait without a fall. Open; reported, not tuned.
- **Every other robustness axis** is unchanged on the final code (50 / 0 / 0; noise 49 / 1 / 0).
- **Still open from the owner's list:**
  - (2) contact-aware joint-limit recovery in single support;
  - (5) hierarchical-WBC torque continuity;
  - (6) faster walking, recovery stepping, footholds and timing, hierarchical WBC under the MPC, longer robustness experiments, CPU profiling.

## Joint-limit recovery, adaptive RTI, joint hold under sensing loss (2026-12-14)
| item | state | commit | decision |
|---|---|---|---|
| (2) Joint-limit violations in single support | **recoverable violations no longer damp.** The supervisor accepts a violation beyond the margin while every command is certified, the joint stops moving deeper after 0.1 s, and within 0.5 s. Foot lifts: standing 220–250 N 6/6 falls → 0/6; walking 3/7/10/11 → 2/3/5/7 falls at 150/180/220/250 N, the controller-only level. Survival does not rely on MuJoCo's limit reaction (same outcomes without plant limits; overshoot 0.10 → 0.50 rad). A soft, contact-aware WBC recovery task exists but is off: it did not help, and at weight 500 it hurt | c4b1c92 | D-051 |
| Held-out stops (D-048) | **RTI-2 walks 100 / 0 / 0 but misses the 20 ms deadline at P99 (22–23 ms).** Adaptive RTI within the deadline: 95 / 5 / 0, unchanged (one extra iteration does not fit at touchdowns). Owner trade-off; RTI-1 stays | c4b1c92 | D-052 |
| Joint hold under sensing loss | DCM-inside-the-support-polygon condition added (necessary, not sufficient). **Not solved:** a hold started in an unload window can collapse later | c4b1c92 | D-052 |

## RTI-2 / adaptive RTI at 50 Hz, WBC continuity, observability, faster walking (2026-12-14; owner request of 2026-12-14)
| item | state | commit | decision |
|---|---|---|---|
| Controlled baseline and end-to-end timing | frozen arms and untouched seed set fixed before any change; request → publication on the monotonic clock with every phase; latency only from sequential pinned runs with thermal records | efb497e, cc44464 | D-053 |
| Redundant SQP work | full step without merit or trial evaluation; no linearization after the last iteration (gate certifies); resuming computes nothing twice; `referenceInput` without a `pinocchio::Data` per call. Bitwise identical closed loop | a37e007 | D-053 |
| Stage-parallel evaluation | persistent pool, deterministic assignment, in-order reductions, held per request; bitwise equal to serial (also TSan). Isolated: derivatives 3.2× on 4 threads | a37e007, 17f9a0a | D-053 |
| Adaptive RTI and late policies | deadline counted from the request stamp; certified candidate kept; arrival classes on time / late (activated while it can be sampled; first bound 10 ms, revised) / expired (never activated) / rejected | 17f9a0a | D-053 |
| MPC thread allocations | 207 → **0** per warm request (bitwise unchanged) | d1e19ca | D-053 addendum |
| **RTI-2 latency** | realtime with the WBC running, 3 threads: request → publication **P99 13.2 ms** (baseline 17.6), max 15.5, **0 of 14 745 over 20 ms**; control tick P99 ≤ 0.70 ms | 17f9a0a | D-053 |
| **Robustness** | RTI-2: **100 / 0 / 0** on the held-out, independent and untouched sets (0 rejected plans; RTI-1 95/5/0, 99/1/0, 100/0/0); ten axes 200/200 for every arm; optimized RTI-1 identical to the original seed by seed | — | D-053 |
| (10) Hierarchical WBC torque continuity | investigated: not the regularization, rank changes or saturation; continuity options (centred regularization, torque and wrench continuity tasks) implemented, off, none a fix; not taken under the MPC | 42a7771, 3447422 | D-054 |
| (11) EKF observability | **computed**: standing 19/21 observable (horizontal translation only); flat-sole rows needed for pitch vs accelerometer bias, heading row for yaw | 2c3b596 | D-055 |
| (11) Faster walking | 0.4 m/s on ground truth with RTI-2 (RTI-1 stops); on the EKF it falls; located in the WBC's use of the estimated orientation; rolling-foot EKF option tried, not a fix | 9515f0a, 4d97b42, 3c19f39 | D-056 |
| RTI-2 promotion | promoted (0bc7908), then **reverted after the margin review: RTI-1 stays the default; RTI-2 is a validated profile** (no stops or rejected plans on the sensor-axis seed sets; same outcomes under packet faults and pushes; foot lifts mixed, 15 of 48 falls against 17; serial P99 only ~1 ms under 16 ms and 19.5 ms with the worker on an E-core; pinned 3-thread P99 11.7–13.2 ms). An earlier "unpinned falls" result was a harness-affinity artifact and is withdrawn; late policies are activated while they can be sampled (a 10 ms bound was measured to be worse) | — | D-053 final decision |

**Not done from the owner's list (stated):** HPIPM warm starting or state reuse (HPIPM ≈ 70 % of an RTI-2 request); a test of an extra iteration that overruns its prediction (worker stalls are tested); the standing and nominal scenarios of the latency protocol (only the sensor scenario was run; its runs include standing before and after walking); dropped requests are counted but not tabulated (0–4 per run); item 10's warm starting, conditioning, activation smoothing and transition initialization; item 11's recovery stepping, foothold and timing optimization and crossover steps (time-varying IMU biases, combined disturbances and longer runs: done, D-057).
| (11) Longer runs, combined disturbances, time-varying IMU biases | 300 s and combined-axis runs 100 % walk on RTI-2 + EKF; simulator bias random walks; 1× and 10× the EKF's assumed walk: 20/20 each over 300 s | 063fb86 | D-057 |

## Faster walking, integration, sensor outages, hardware interface (2026-12-15; owner requests of 2026-12-15)
| item | state | commit | decision |
|---|---|---|---|
| Cause of the faster-walking failure | **found:** the MPC's contact-wrench reference was taken at the wrong sole points, and the EKF took the compliant sole for flat. D-056's conclusion is superseded. A bug fixed on the way: the WBC's momentum drift used a centre-of-mass velocity that Pinocchio does not compute there | 067e097, bfce3b1, fd3350d | D-058 |
| Profile C | **0.2, 0.3, 0.4 m/s on 300 of 300 untouched runs** (shipped: 55). The acceptance rule set beforehand **failed** (one stop more, more falls after outages), so it is the owner's preferred profile for speed and not the default; committed as `config/profile_c.conf` | 7abd8f2, c726c92, d9173d1, 4971382 | D-060 |
| QP warm start | 33 % (RTI-1) and 50 % (RTI-2) fewer interior-point iterations, same plans; off; seed sets pending | daaaefe, 7abd8f2 | D-059 |
| WBC hierarchy | jitter explained (the top level switches between achievable and not) and reduced by angular momentum in the top level; seeds under the MPC pending | 609fa83 | D-061 |
| Inputs between stages; responsive footholds | implemented, off; footholds: pushes at 0.3 m/s 4 → 14 of 16, at 0.1 m/s 12 → 10 | abeec79, 182fa9d, 4265a9f | D-062, D-063 |
| Torque prediction at speed | the loss of correlation was first a metric artifact, then the WBC's own choice of contact wrenches | 52869ab, 853acd8 | D-064 |
| Integration of the dynamics | analytic, midpoint, hybrid steps; exactness conditions tested; 60 times smaller error over the horizon, **no benefit in closed loop**; Euler stays | a15c91f, fc61d57, d524891, 2fc6830 | D-065, D-066 |
| Sensor outages, paired by seed | **profile C is worse** (+5.7 points of falls, interval +3.6 to +7.7), mostly just after touchdown; the earlier "within chance" was wrong | edaa883, 2fc6830 | D-068 |
| Planner–WBC consistency | on `exp/mpc-wbc-consistency`; acceleration feed-forward **rejected** by its fixed criterion; nothing taken over | 557eaf2 (branch) | D-069 |
| **M12 hardware interface** | simulation only, nothing connected: read-only observer, independent command certifier, DDS `RobotIO`, simulated robot on DDS, controller without simulator, scenario matrix, frozen deployment `laptop_v1`, read-only checklist | 7cec555 … 9886aef | D-067 |

**M12 acceptance (PLAN §15), in simulation:**
- [C] SDK2 RobotIO: done on loopback. [C] DDS compatibility: checked against Unitree's C++ types and Python SDK; **not against the robot's firmware.**
- [C] Maps and semantics: slots against Unitree's sources, directions, torque signs, motor law and IMU conventions against the model; **zero offsets, directions and actuator limits of the physical robot unread.**
- [C] Independent CRC test: done. [C] Watchdogs: done (10–12 ms to damping; control thread, state stream, program end).
- [M] Latency: BENCHMARKS.

**Not done from the owner's list (stated):** seed sets for D-059, D-061, D-062; optimized footholds and contact timing inside the MPC; self-collision avoidance; upper-body freedom; a recovery strategy for prolonged sensing loss; the launch gate for hardware.

## Laptop deployment preparation (2026-12-16; owner request of 2026-12-16)
| item | state | commit | decision |
|---|---|---|---|
| (2) Pacing of the control loop | **fixed, for the second time.** The first correction skipped 1 to 26 % of the control periods while every scenario "passed". `TickPacer` with injected time and ten unit tests; frequency counted on the robot's side: 500 Hz, ≤ 0.001 % missing in 10 min, clocks 300 ppm apart followed without drift | f9e06ed | D-067 |
| (3) Stalls | **cause established by experiment:** competition for the CPU. Not memory, swap, heat; pinning and locked memory do not help. The controller refuses to start on a busy laptop. No privileged change made | 06d0309 | D-070 |
| (4) Revalidation | criteria written first; 256 runs per the matrix plus a repeated load group. both pass the scenarios; **both certifiers can stop normal operation**: `laptop_v1` in 7 of 40 min of walking, `laptop_v2` in 1 of 200 min | 5e6314c | D-070, DEPLOYMENT_READINESS |
| (5) Interface review | six gaps closed (closed terminal, hanging writer, refused writes, motor faults, start posture, state rate); other publishers detected; layout, checksum, slots, semantics checked against Unitree's sources | f9e06ed, 06d0309 | D-067, D-070 |
| (6) Commissioning | read-only session with raw recording, replay and guided joint check, rehearsed; checklist by stage with its own authorizations | 30b9ea7 | – |
| (1) Latency | per stage over DDS and for the MPC alone; no deadline missed walking for 10 min, 0.1–0.2 % late (none lost) while standing, caused by the low-power cores | 5e6314c | BENCHMARKS |
| (7) Integrators | closed: midpoint and hybrid meet the rule, no benefit, Euler stays | 5e6314c | D-066 |
| (7) QP warm start | closed: **rejected** by its fixed rule (more rejected plans on all four seed sets, rare requests of 42 to 49 ms) although the median falls by 13 to 36 % | 312bcf4 | D-059 |

## M12 — 2026-12-16/17: after the first read-only session
- **Robot read.** Revision 4, PR mode, 23 joints named and signed as in the model, IMU axes, 1.4 million messages without a checksum fault (`docs/HARDWARE_FINDINGS.md`).
- **Its message stream** (1 052 messages, 1 000 usable states per second) would have been refused at the start. The controller now ticks on the laptop's own 2 ms clock for such a stream (D-071); the simulated robot sends like the real one.
- **IMU:** the 18 mrad between quaternion and accelerometer are a rotation between the quaternion's and the raw sensors' frames, not an accelerometer bias (three independent checks). Joint velocities have offsets of up to 5 mrad/s. Both are in the simulation now; with them nothing falls (520 simulated minutes).
- **Joint zeros** of 10 mrad make simulated walks fall; they are unchecked on the robot.
- **Motor limits:** `laptop_v2` uses ankle torque above Unitree's present limit; candidate `laptop_v3` does not (D-072, `docs/MOTOR_LIMITS.md`).
- **Start command:** every signal reaches the controller now.
- **Found:** walks stop at the 4th step in 2 to 3 % of the runs, also before; one extra iteration after a rejected plan removes it (300 fresh seeds); not taken over.
- **Second acceptance:** 4 of 131 runs of `laptop_v2` and 3 of 131 of `laptop_v3` fail (`docs/DEPLOYMENT_READINESS.md`).
- Owner's decisions pending: envelope (`laptop_v2` or `laptop_v3`), the extra iteration, the scenario "every third slot missing", stage 1b.

## M12 — 2026-12-17: toward the first command (D-071 to D-073)
- **Walking stops at the 4th step, found and fixed:** a contact change on a stage midpoint; 400 seeds 12 stops before, 0 after.
- **Stage 2a** (damping only): program, state table, ownership diagnostic, simulated motion_switcher; matrix 69 of 69 after fixes.
  Loopback only; a robot-network build is a proposal for review (`docs/ROBOT_BUILD.md`).
- **Joint zeros:** knees and the common ankle-roll offset measured on the robot (1 to 3 mrad); only the latter matters in simulation
  (tolerance about 5 mrad).
- **Motor limits:** official sources compared; `laptop_v3` with Unitree's lower ankle limit; questions to Unitree ready.
- **Third acceptance:** 127 of 134 per version (FAIL); failures from an obsolete scenario, a laptop hiccup and swapping.
- Open: sanitizers of the model-heavy parts (memory), the MPC core restriction (experiment), lockstep statistics with the fix,
  the full acceptance of the current version; every physical step needs its own authorization.

## M12 — 2026-12-18: the robot build (D-074, D-075), for the owner's review on `hw/robot-network-build`
- **Three programs can command the robot in the robot build only** (`g1_stage2a_damping`, `g1_posture`, `g1_dds_control`), behind
  one launch gate (`humanoid_hw/launch_gate.hpp`); default builds contain none of it (checked with `nm`). Not run on the robot.
- **Stages 2b and 3:** the posture stage and single-joint tests. **Stage 4:** the supported start, the handover from the posture
  stage to the controller in one process, possible only while the feet carry 50 to 90 % of the weight (an experiment in
  simulation; the controller has no model of a support force).
- **Simulated robot made stricter:** a hoist, command-loss models, applied foreign commands, per-slot witness, joint log.
- **Open:** the fallback (kp 300 hold drops the feedforward at the switch) and competing writers: evaluated, not decided; the
  firmware's behaviour when commands stop; the gains from stage 2b; Unitree's answers.

