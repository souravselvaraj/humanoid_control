# Humanoid MPC framework — engineering plan

**Status:** approved with revisions (2026-12-11). This document is the source of truth for the architecture, milestones and acceptance criteria. Decisions with rationale are logged in `docs/DECISIONS.md`, progress in `docs/PROGRESS.md`, and measurements in `docs/BENCHMARKS.md`.

## 0. Purpose, priorities, non-goals
The goal is a transparent, reliable, research-oriented humanoid control framework for the **Unitree G1 EDU 23-DoF**. It uses **separate centroidal NMPC and whole-body control**, Pinocchio, MuJoCo, C++17, HPIPM, and optional CUDA. It must be significantly simpler and more extensible than legged_control. The primary hardware target is the **robot's onboard Jetson**.

**Priorities**, in order:
1. mathematical correctness;
2. hardware safety;
3. simplicity and maintainability;
4. reliable hardware deployment;
5. closed-loop control performance;
6. real-time computational performance;
7. GPU acceleration;
8. future research extensibility.

**Non-goals:**
- a general-purpose optimal-control library (no OCS2/acados replacement);
- recreating legged_control's complexity;
- unified full-order MPC at this stage (a possible M14 research backend);
- ROS/ROS2, even at build time;
- OCS2;
- a mandatory Python runtime.

## 1. Fixed architectural decisions
| Area | Decision |
|---|---|
| MPC | Full kinematic-centroidal NMPC with **all 23 joints** |
| WBC | Separate torque-level controller on the CPU, initially at 500 Hz |
| Estimation | Hardware-compatible floating-base estimator |
| Safety | Independent safety supervisor |
| Execution | MPC runs asynchronously, initially at 50 Hz; 100 Hz is investigated only after 50 Hz is reliable |
| GPU | Optional acceleration of the MPC pipeline; the CPU backend is always the numerical reference |
| Robot / deployment | Unitree G1 EDU 23-DoF, onboard Jetson as primary target |
| Simulation / model | MuJoCo is the simulated plant; Pinocchio is the authoritative control model |
| Solvers | HPIPM + BLASFEO for the MPC; ProxQP or HPIPM-dense for the WBC, chosen by benchmark |
| Language | C++17 and CUDA |
| Dependencies | Reproducible: `uv.lock` plus pinned CMake dependencies |

## 2. Verified facts (2026-12-11)

### Dev laptop
- **CPU:** Intel Core Ultra 7 255H. P-cores are CPU0–5 (5.1 GHz), E-cores 6–13, LP-E cores 14–15. AVX2+FMA, no AVX-512. 15 GiB RAM.
- **GPU:** RTX 5060 Laptop, sm_120, 8 GB, 50 W. It drives the display, persistence mode is off, and it idles in P8 with the PCIe link at Gen1 (Gen5 x8 maximum). Driver 580.173 is CUDA 13.0-capable. **No CUDA toolkit is installed**; sm_120 needs CUDA ≥ 12.8.
- **OS:** kernel 7.1 PREEMPT_DYNAMIC, not RT. `ulimit -r` is 0.
- **Toolchain:** gcc 11.4, CMake 3.22 (system), uv 0.11.14.
- **Unitree SDK2:** @21d0a3b, installed in `/usr/local` with its bundled CycloneDDS **0.10.2**. A separate `~/cyclonedds` (0.10.5) also exists and is an ABI-mixing hazard.

### Jetson — community docs only, UNVERIFIED
- PC2 is a Jetson Orin NX at 192.168.123.164: Ubuntu 20.04 aarch64, kernel 5.10.104-tegra.
- That suggests L4T 35 / JetPack 5.1, with CUDA 11.4 and gcc 9.
- Depending on the module variant, 6 or 8 Cortex-A78AE cores.
- sm_87 integrated GPU with unified memory. FP64 rate undocumented.

### G1 interface
Sources: SDK2 source; unitree_mujoco @1eb6642.
- **Topics:** `rt/lowcmd` and `rt/lowstate` (hg IDL), plus `rt/secondary_imu` (torso). 35 motor slots. The examples run a 2 ms loop. CRC32 (poly 0x04C11DB7) over the struct.
- **23-DoF slot map** (by joint name):

  | Joint group | Joint index | SDK slot |
  |---|---|---|
  | Legs | 0–11 | 0–11 |
  | waist_yaw | — | 12 |
  | Left arm | — | 15–19 |
  | Right arm | — | 22–26 |

  Slots 13, 14, 20, 21, 27 and 28 are invalid.
- **MotorCmd** fields: {mode, q, dq, tau, kp, kd}. The law τ = τ_ff + kp(q_des−q) + kd(dq_des−dq) is stated only in the simulator; the hardware rate is unknown.
- **IMU:** quaternion order **(w,x,y,z)**. The LowState IMU is on the pelvis. **No foot force sensors.**
- **Mode fields:**
  - `mode_pr`: PR is serial ankle control, with the firmware handling the linkage.
  - `mode_machine`: 1 = old 23-DoF, 4 = rev_1_0. The bridge sets it to 4 for any scene whose name contains "23".

### Models
- **Two 23-DoF URDFs:** `g1_23dof.urdf` (34.13 kg) and `g1_23dof_rev_1_0.urdf` (32.11 kg). They differ in torso mass, waist offset, and hip-roll limits (88→139 N·m, 32→20 rad/s).
- **Pinocchio + free-flyer:** nq=30, nv=29, 23 actuated. Verified for both.
- **Revision status:** Unitree marks rev_1_0 as "up-to-date". **unitree_mujoco's 23-DoF MJCF is the OLD revision but publishes mode_machine=4.**
- **Foot contact:** 4 spheres (r=5 mm) in `ankle_roll_link`. Sole plane z = −0.035. Support region x ∈ [−0.05, 0.12], |y| ≤ 0.025 (heel) to 0.03 (toe).
- **rev_1_0 MJCF:** 47 mesh geoms. 27 are visual-only; **20 are collision geoms** (self-collision, knee/hand/torso contact). Inertials are explicit, so meshes do not affect mass. Simulation **requires** the meshes, which are fetched at configure time from the pinned upstream archive (SHA-256 verified). *Corrected in M0; the planning-time claim that all mesh geoms were visual-only was wrong.*

### Libraries
- **PyPI wheels:** manylinux_2_28 for x86_64 and aarch64; glibc ≥ 2.28 is met by Ubuntu 20.04's 2.31.
  - libpinocchio 4.1.0 (C++-only cmeel wheel; deps cmeel-boost 1.90, cmeel-urdfdom, libcoal)
  - proxsuite 0.8.4
  - cmake 4.5.1
  - ninja 1.13.2
  - cmeel-eigen 3.4.1
- **Not on PyPI or conda-forge:** HPIPM 0.1.4 and BLASFEO 0.1.4.3, both BSD-2.
- **BLASFEO targets:** `X64_INTEL_HASWELL` for the laptop, `ARMV8A_ARM_CORTEX_A76` for the Orin (nearest to the A78AE).
- **MuJoCo:** official tarballs with SHA256 for x86_64 and aarch64. 4.1.0 is the latest, a new major version; 3.17.0 is the last 3.x.
- **Pinocchio 4.x:** C++17 minimum; `model.armature` is used in CRBA/ABA; **no GPU code** (checked at devel @eed9882).

## 3. Existing-implementation review
This is a source-level review. All clones are listed with commits in `docs/DECISIONS.md`.

### legged_control @a7f381c (BSD-3; OCS2, ROS1)
- **Model:** x = [h/m, base position, **ZYX Euler**, q_j]; u = [3D world-frame point forces, q̇_j]. SQP with one iteration per tick at 100 Hz.
- **Hard equalities, eliminated by projection:**
  - zero force in swing;
  - zero velocity in stance;
  - swing normal velocity.
- **Penalties instead of constraints:**
  - The friction cone is a **relaxed-barrier penalty**; with ε=25 it softly forces F_z ≥ 16.7 N.
  - No joint or torque limits in the MPC.
- **WBC:** weighted qpOASES QP with an outer-approximating pyramid. **Solver status is never checked.**
- **Estimator:** linear KF.

### OCS2 @2638675
- `SqpSolver` **linearizes inequalities but never passes them to HPIPM: they are silently dropped.**
- `IpmSolver` uses slack condensation; DDP uses an augmented Lagrangian.

### wb_humanoid_mpc @6fb34bb (BSD-3; ROS2/OCS2)
- Uses the G1 *29-DoF* URDF minus the wrists, which is a different 23-joint set from our robot.
- 6D world-frame wrenches. Cone and CoP are relaxed barriers. No torsional or torque limits.
- **No WBC and no estimator:** it uses ground truth and contact flags that are always true.
- The code admits inverse-dynamics bugs. The whole-body model drops the M_bb coupling.

### MPCGPU @3a55f78 (MIT)
- Frozen iiwa14 artifact, fp32.
- **No inequalities.** Euclidean axpy update. Schur-PCG needs Q_k and R_k to be block-diagonal and invertible.
- The maintainers' RTX 5090 re-run shows PCG early exits.
- Shared memory is too large at whole-body size (n=58). It would fit at centroidal size (n=35). **Do not fork.**

### GRiD @feb1fee (v0.7.5, MIT, alpha)
- Python codegen to header-only CUDA.
- **Has:**
  - a quaternion floating base (xyzw);
  - RNEA/ABA/CRBA and their derivatives;
  - CCRBA, ∂A/∂q, Ȧ;
  - Jacobians;
  - contact-wrench f_ext with derivatives;
  - an SE(3) integrator;
  - equivalence tests against Pinocchio.
- **Caveats:**
  - spatial vectors are [ω; v] and wrenches [angular; linear];
  - fast-math flags are recommended;
  - the bundled G1 is the 29-DoF model;
  - shared-memory fit at nv=29 is unverified;
  - documentation and code disagree on floating-base f_ext gradients.

### GATO @60a9597 (MIT; MPCGPU successor)
- Python-first, batched.
- Floating base only for Go2 at **N=16** ("longer horizons are compile blowups").
- Constraints use barrier, ADMM ("approximately hard") or augmented Lagrangian; finite-budget solves need not be feasible.
- Standing only.

### mpx @76ac402 (BSD-3 JAX; `jax_ocp_solvers` submodule has **no license**)
- One SQP iteration per tick, with a parallel-scan Riccati.
- Relaxed-barrier inequalities. In the H1/Talos whole-body objectives the friction cone is **computed but never added to the cost**.

### MPPI / MJPC / MuJoCo-iLQR (MIT / Apache-2.0)
- Contact-implicit, with only the control box enforced hard.
- MuJoCo-iLQR on H1 hardware: trotting in place, with mocap.

### Solver libraries
- **HPIPM:**
  - per-stage dims and equality flags (nbxe/nbue/nge);
  - soft constraints only when ns > 0;
  - IPM modes and warm-start modes 0–3;
  - exports Riccati K/k/P/p;
  - partial condensing and a dense QP solver;
  - caller-allocated memory.
- **ProxQP:** augmented Lagrangian, so constraints hold only to `eps_abs` (default 1e-5).
- **aligator:** ProxDDP, feasible only at convergence; heavier dependencies.
- **acados:** no manifold support.
- **cuDSS 1.0:** proprietary; LDLᵀ with inertia and a uniform-batch API; CUDA ≥ 12; no published small-KKT latency.
- **OSQP-CUDA:** ADMM with PCG.

### unitree_mujoco @1eb6642 (BSD-3)
- PD + feedforward runs at 1 kHz wall-clock, asynchronously from `mj_step`.
- Ignores CRC, mode and `mode_pr`. No command timeout. `tau_est` is ideal.
- IMU is noiseless and sits at the pelvis origin.
- **Use it for DDS plumbing tests only.**

## 4. Solver approach comparison and decision
| criterion | GPU MS-SQP (custom) | GPU iLQR/DDP | parallel primal-dual (mpx) | GPU MPPI | GPU QP/KKT libs | hybrid CPU–GPU | **CPU structured (HPIPM)** |
|---|---|---|---|---|---|---|---|
| hard friction/CoP/limits | ✓ if IPM inside | ✗ (box on u / AL) | ~ (penalties as shipped) | ✗ | ✓ cuDSS-in-IPM / ~ OSQP | as chosen | **✓ (ns=0)** |
| 6D wrench, torsion, switching | ✓ | ✓ | ✗ shipped | implicit | — | ✓ | **✓ per-stage dims** |
| feedback policy | ✓ Riccati | ✓ | discarded | ✗ | — | ✓ | ✓ (validity to be studied) |
| stage-parallel | ✓ log N | ~ | ✓ | ✗ | ✗ | partial | ✗ (derivatives in parallel only) |
| candidate-parallel | ✓ | ✓ | ✓ | **✓✓** | ✓ batch | ✓ | ~ threads |
| tail latency | ~ | ✓ fixed work | ~ | ✓ fixed samples | ✗ for small systems | ~ | **✓ deterministic + cap** |
| numerics | ~ FP32 risk, FP64 weak | ~ | ~ explicit inverses | ✓ | ✓ | ~ | **✓ FP64** |
| deployable C++ on Jetson | ~ large effort | ~ | ✗ JAX | ~ | ~ CUDA ≥ 12, proprietary | ~ | **✓ C, BSD-2, aarch64** |

**Decision:** CPU-first multiple-shooting SQP over HPIPM, with all constraints explicit. GPU acceleration stays an important objective, but it comes after the working CPU controller (M10). It uses a common OCP formulation with interchangeable numerical backends.

| Option | Verdict |
|---|---|
| **MPCGPU** | Not forked. |
| **GRiD** | Only with verified benefit and verified Pinocchio agreement. |
| **cuDSS** | Only for batched same-pattern KKT systems, and only on CUDA ≥ 12. |
| **Custom GPU kernels** | Only where profiling of the complete CPU pipeline shows the bottleneck. |

**Why not GPU-first.** These are estimates, to be measured in M0, M1 and M10.
- **The problem is small.** n_x = n_u = 35 and N = 25–50, i.e. 1.75–3.5 k primal variables. One Riccati factorization is about 10·n³ FLOP per stage, so 11–21 MFLOP. An IPM needs about 10–20 factorizations.
- **GPU FP64 is weak.** An IPM is ill-conditioned near convergence.
- **The parallel-scan gain is small.** It saves only 6–8 levels at N ≤ 50, against µs-scale launch and sync costs.
- **The Jetson may flip the trade-off.** Its CPU is weaker and its memory is unified. So the Jetson decides; laptop results are preliminary.

## 5. Module responsibilities and interfaces
- **Canonical robot state** (shared, never MPC-specific): `RobotState { t; q ∈ R^30 (Pinocchio: p, quat xyzw, joints in model order); v ∈ R^29 (base LOCAL [v; ω], joint rates); contact belief }`. The MPC derives its own x from it.
- **MPC.** Predictive optimization of centroidal momentum, base configuration, joint configuration, contact wrenches and joint velocities.
  - It publishes an **MpcPolicy**:
    - t0, time grid and validity interval;
    - x*, u*, wrench trajectory, joint q/v references, base references;
    - contact mode schedule;
    - solver status, nonlinear defects, constraint residuals, timing;
    - optional gains, only after validation (§6.6).
  - It never waits on the WBC.
- **WBC.** Turns references into torques using full rigid-body dynamics. It depends only on `RobotModel`, `ContactSet` and a **reference struct**, never on HPIPM, CUDA or SQP internals.
  - It runs independently of the MPC and never waits for the MPC or GPU.
  - It is testable with hand-made references (a standalone app).
- **Policy evaluation** is separate from WBC optimization:
  - manifold-aware interpolation (`pinocchio::interpolate` / slerp; never Euclidean quaternions);
  - wrenches are never interpolated across contact transitions; a wrench is zero whenever its contact is inactive.
- **RobotIO.** Exactly two implementations, so the interface is justified: direct MuJoCo, and Unitree SDK2. The SDK2 one is shared by the unitree_mujoco DDS bridge and the physical G1.
- **Interface policy.** An abstraction is introduced only when its second implementation exists. Until then the backend-neutral OCP-QP data structure is concrete and HPIPM is the only solver; the `OcpQpSolver` interface arrives with the GPU backend. The estimator is a single concrete class.

## 6. Mathematical formulation
Full derivations go in `docs/MATHEMATICS.md`, each written before its module is implemented.

### 6.1 Conventions
These are safety-critical; every converter gets a round-trip test.

| Item | Convention |
|---|---|
| World frame W | z-up; g = (0, 0, −9.81) |
| Spatial vectors | **[linear; angular]**; wrenches [f; τ] |
| Pinocchio free-flyer | q = [p; quat **(x,y,z,w)**]; v_b in base LOCAL frame |
| MuJoCo free joint | qpos quat **(w,x,y,z)**; qvel = [world linear; body angular] |
| Unitree IMU | quat **(w,x,y,z)** |
| Pelvis IMU pose | (0.04525, 0, −0.08339) in pelvis, rev_1_0 |
| GRiD, if used | [ω; v] and [angular; linear] |
| Internal quaternion type | `Eigen::Quaterniond` only |
| Joint order | Pinocchio model order |
| Hardware slots | mapped by **name** |

### 6.2 MPC model
All 23 joints are in the primary model.

**State and input**
- x = (h̄ = h/m ∈ R⁶, q_b ∈ SE(3), q_j ∈ R²³).
  - The tangent dimension is **35**.
  - Storage is 6 + 7 + 23 = 36 values, because the base orientation is a quaternion.
- u = (w_L, w_R ∈ R⁶, v_j ∈ R²³), so **35** inputs.

**Dynamics**
- ḣ̄_lin = g + (1/m) Σ f_i^W
- ḣ̄_ang = (1/m) Σ [(p_i(q) − c(q)) × f_i^W + τ_i^W]

Here f_i^W and τ_i^W are the wrench mapped to world axes about its reference point p_i (§6.3).

**Base velocity recovery**
- A_G = [A_b A_j] comes from `computeCentroidalMap`.
- v_b solves A_b v_b = m h̄ − A_j v_j with an **LU/LDLT solve, never an explicit inverse**. A_b is 6×6 and is the composite inertia in a moved frame, so it is positive-definite up to the frame transform.
- The condition number of A_b is monitored and logged.

**Discretization**
- q⁺ = q ⊕ dt·v (`pinocchio::integrate`), explicit Euler.
- Higher-order integration only after a step-size study shows a benefit.

**Linearization**
- Uses `dIntegrate` / `dDifference`.
- ∂v_b/∂q = −A_b⁻¹ ∂(A_G v)/∂q|_v, applied as a solve, with the right-hand side from `computeCentroidalDynamicsDerivatives`.
- Every derivative is checked against central finite differences on the manifold.

**Legs-only variant (optional benchmark only)**
- Arms and waist become time-varying parameters in the CMM.
- Approximation introduced: their motion cannot be re-optimized for balance, and model–reference mismatch enters as a disturbance. This is documented when implemented.

**Cost**
- ‖x ⊖ x_ref‖²_Q + ‖u − u_ref‖²_R + terminal cost.
- u_ref is the gravity-compensating wrench split.
- Gauss–Newton Hessian; constraint curvature is omitted, and this is stated.

### 6.3 Contact formulation
The design is generic; feet are just the first users.

**Concepts kept separate**
- **robot contact frame C** (on a link);
- **environment surface frame S** (world-fixed normal; it does *not* rotate with the foot);
- **wrench reference point** (where the wrench variable's moment is taken);
- **contact anchor A** (world pose recorded or planned at touchdown);
- **activation** (planned or estimated);
- **confidence**;
- **type** (Point3 / Surface6; later sliding, object contacts).

**Wrench variable**
- Expressed in **S axes about the reference point on the sole**.
- Friction, unilateral, CoP and torsional rows are therefore linear in u, and independent of the foot's instantaneous orientation.
- Moving the reference point changes the moment: τ' = τ + (p − p') × f. This transformation is derived and unit-tested.

**G1 sole (initial)**
- Reference point (0.035, 0, −0.035) in `ankle_roll_link`.
- Conservative rectangle: half-lengths X = 0.085, Y = 0.025, scaled by a margin s = 0.85.
- **Simulation geometry only.** The real sole must be measured before hardware use. Every conservative approximation is documented.

**Contact wrench cone**
- Closed form for a rectangle with an inscribed friction pyramid (μ/√2), unilateral force, CoP, and torsional friction.
- **Derived independently** and tested by sampling feasible and infeasible wrenches against the exact cone definitions.

**Stance kinematics** (stabilized)
- J_C(q) v = −K_c e_C, with e_C = [p_C(q) − p_A ; log₃(R_Aᵀ R_C(q))].
- The frames used for e_C and for J are stated explicitly and kept consistent; this is documented and tested.
- WBC version: J_C v̇ + J̇_C v = −K_d J_C v − K_p e_C.

**Contact events**
| Event | Handling |
|---|---|
| Touchdown / liftoff | Follow the plan, but **activation used by the WBC = estimated** |
| Early touchdown | Switch the foot to stance with a wrench ramp, and replan |
| Late touchdown | Stay in swing with zero wrench, and replan |
| Unexpected contact loss | Drop the contact constraint; the safety supervisor decides |
| Slip | Detected from the stance-foot velocity estimate; raises the friction margin; reported |

- **Planned/estimated mode disagreement invalidates the current policy** and triggers an immediate MPC replan. A previous policy is never assumed valid after a physical mode change.

**Straight-knee singularity**
- Near a straight knee, the 6D stance rows of a 6-DoF leg lose rank.
- Mitigations: bent-knee references, a knee lower bound, a per-stage SVD rank check, regularization, and a test.

### 6.4 Constraints and their enforcement
| Constraint | MPC mechanism | WBC mechanism | Status |
|---|---|---|---|
| Contact wrench cone (friction, unilateral, CoP, torsional) | general linear rows in u (HPIPM `ng`) | linear rows | hard |
| Swing wrench = 0 | input bounds flagged as equality (`nbue`) | variables fixed or removed | hard |
| Stabilized stance kinematics | linearized equality (`nge`) | acceleration equality | hard; first-order under RTI |
| Swing normal velocity | linearized equality | swing task (cost) | hard (MPC) |
| Swing horizontal / orientation | cost | cost | soft by design |
| Joint position limits | state bounds + **exact-ℓ1 slack** | viability acceleration bounds (Del Prete 2018) | **relaxed** (MPC) / hard (WBC) |
| Joint velocity limits | input bounds | viability bounds | hard |
| Actuator torque limits | **not representable** in the centroidal model (stated limitation) | hard, on the **total** torque incl. motor PD | hard (WBC); MPC-side approximation later only if WBC infeasibility recurs |

**Relaxed joint-position limits — full specification**
- **Why:** the measured state can lie outside the limits, and the QP must stay feasible.
- **Slack definition:** s ≥ 0, with q_min − s ≤ q_j ≤ q_max + s.
- **Penalty:** ρ‖s‖₁, with ρ above the dual-norm estimate (exact penalty).
- **Maximum permitted violation:** s_max = 0.02 rad (initial; justified in M7).
- **Rejection:** if s > s_max, the policy is rejected.
- Slack usage is logged every tick.
- No other constraint is relaxed. Any future relaxation must be logged in DECISIONS.md with the same five items.

### 6.5 Minimal SQP layer
**Included:**
- multiple-shooting transcription;
- dynamics and constraint linearization;
- a Gauss–Newton cost;
- Levenberg–Marquardt regularization (keeps the reduced Hessian positive-definite for HPIPM's square-root Riccati);
- warm start from the time-shifted previous solution;
- manifold retraction x ⊕ α δx;
- an ℓ1-merit backtracking line search (Armijo, at most 5 trials);
- iteration limits (RTI: one SQP iteration per tick initially);
- convergence and feasibility checks.

**Not included:** generic expression systems, autodiff, plugin solvers.

**Statuses distinguished and logged separately:**
1. **QP convergence** — the HPIPM status and its KKT residual.
2. **Nonlinear OCP convergence** — stationarity, using the QP multipliers.
3. **Linearized constraint satisfaction.**
4. **Nonlinear constraint satisfaction** — re-evaluated on the updated trajectory.
5. **Dynamic feasibility** — nonlinear defects ‖x_{k+1} ⊖ F(x_k,u_k)‖.
6. **Policy usability** — the acceptance test below.

**Policy acceptance.** Bounded and explicitly justified; publish only if all hold:
- all values finite;
- QP status OK, or iteration cap reached with residual ≤ tolerance;
- nonlinear defects ≤ δ_d;
- stance-kinematics residual ≤ δ_c;
- cone rows ≤ ε;
- slack ≤ s_max;
- x0 consistent with the estimate used;
- contact mode at t_now consistent with the estimate;
- result available before its validity starts.

Thresholds are derived and documented in M7. Otherwise the previous policy stays valid until `valid_until`, and the safety supervisor then decides. **No constraint is ever silently discarded:** every constraint term must have a solver consumer, asserted at construction, and residuals are logged per constraint group.

### 6.6 Feedback gains
HPIPM's Riccati K is the gain of the *QP with its current active set*. It is not a feasible constrained MPC feedback law.

Initial operation is **nominal trajectory tracking through the WBC**. Gains are introduced only after validating:
- the mathematical interpretation;
- closed-loop stability;
- constraint violations caused by the corrections;
- contact-mode consistency;
- behavior outside the linearization region.

### 6.7 WBC
**Decision vector:** z = (v̇ ∈ R²⁹, w ∈ R^{6n_c}, τ ∈ R²³). τ may be eliminated through the actuated rows; the choice is made by benchmark.

**Hard constraints:**
- the dynamics M v̇ + b = Sᵀτ + Σ J_Cᵀ w_C, with armature;
- stabilized contact acceleration;
- the cone, unilateral, CoP and torsional rows on active contacts;
- zero wrench on inactive contacts;
- total-torque limits;
- joint-viability bounds.

**Weighted tracking:**
- MPC wrenches;
- base motion;
- centroidal momentum;
- swing foot;
- posture;
- upper body;
- regularization.

There is no upper/lower-body split. **Two modes over the same task definitions** (owner requirement 2026-12-13, D-029): a single-level weighted QP, and a strict hierarchical weighted WBC (lexicographic, sequential QPs with exact preservation of higher levels; MATHEMATICS §11). Hard physical constraints apply at every level. Weighted is the operational baseline if strict hierarchy cannot meet the 2 ms period.

**Total-torque accounting.** The motor applies τ_total = τ_ff + kp(q_des−q) + kd(dq_des−dq). The WBC sends τ_ff = τ_wbc − kp(·) − kd(·), evaluated at the latest measurement. The safety supervisor bounds the predicted τ_total, with a margin for the motor using fresher data. Firmware behavior must be verified before hardware use.

**Solver choice (M4).** HPIPM-dense vs ProxQP on the actual problem. Criteria:
- solve time and tail latency;
- warm start;
- robustness;
- equality and inequality residuals;
- infeasibility handling;
- allocation behavior.

**Fairness caveat (recorded in M0).** ProxQP is header-only Eigen code. Under D-007 it is compiled for the baseline ISA (SSE2), whereas HPIPM-dense uses AVX2/FMA BLASFEO kernels. In M0, baseline-ISA Eigen GEMM reached about 22 GFLOP/s against 63–67 GFLOP/s for BLASFEO. The comparison must report this; any timing difference smaller than this ISA gap cannot be attributed to the algorithms.

### 6.8 Estimation
**Initial estimator:** a linear contact-aided KF.
- State: base p, v and stance-foot positions in W.
- Orientation and angular velocity come from the IMU, after compensating the IMU offset and checking its frames.
- Measurements: stance-foot kinematics, with covariance scaled by contact confidence.

**Invariant or error-state EKF:** only after the KF's limitations are measured, and compared on identical recorded data. No estimator abstraction.

**Other rules:**
- No foot force sensors are assumed, and no vendor base state is used.
- The quality of `tau_est` is studied before it is used for contact or momentum estimation.
- Ground truth is used only for debugging, initialization and evaluation.

## 7. GPU strategy, gate and numerics
**Common formulation.** One OCP formulation with CPU and GPU numerical backends. The CPU backend is always operational and serves as the numerical reference.

**Candidates to investigate (M10):**
- batched dynamics, derivatives, constraints and Jacobians;
- stage-wise linearization and matrix assembly;
- Riccati recursion, KKT factorization and IPM iterations;
- parallel contact-schedule hypotheses;
- multi-start optimization;
- sampling-based warm starts.

**Gate.** Applies to the complete constrained MPC pipeline, not to microbenchmarks.
- *Scope of each measurement:*
  - dynamics, derivatives, and cost and constraint evaluation;
  - matrix assembly and QP construction;
  - QP optimization;
  - transfers and synchronization;
  - SQP updates;
  - policy validation and policy generation.
- *Comparison rule:* compare equivalent problems — same dynamics, constraints, discretization, precision requirements, tolerances, stopping criteria and feasibility requirements. An unconstrained GPU Riccati is never compared against a constrained HPIPM solve as if they were equivalent; such microbenchmarks only locate opportunities.
- *Metrics:*
  - median, P95, P99 and maximum latency;
  - deadline misses;
  - constraint violations, KKT residuals and nonlinear defects;
  - objective convergence;
  - power and thermal behavior, where measurable;
  - **WBC timing under concurrent GPU load.**
- *Adoption:* adopt if the GPU gives a meaningful end-to-end latency improvement, or enables larger feasible formulations without degrading the RT loop. 1.5× is a *desirable target*, not a hard requirement.

**Precedence.** The Jetson is decisive; laptop results are preliminary. Missing Jetson access never blocks CPU work, and GPU work never delays the first CPU locomotion controller.

**Numerics:**
- Investigate FP64, FP32 and mixed precision, with scaling, regularization, iterative refinement and residual recomputation.
- FP32 is not assumed sufficient for a constrained IPM.
- Important KKT and feasibility residuals are recomputed in FP64 on the CPU.
- Test on both nominal and ill-conditioned problems.
- **No fast-math flags by default.** Introduce them only after measuring their numerical effect.

**Jetson CUDA branches.** Under JetPack 5 (CUDA 11.4) only custom C++17 kernels are possible — no cuDSS and no GATO. Under JetPack 6 (CUDA 12.6) cuDSS and GRiD become possible. The vendor image is never changed without approval.

## 8. Real-time execution
**Pipeline:**
1. sensor reception;
2. estimation;
3. reference and contact planning;
4. asynchronous MPC;
5. policy evaluation at high rate;
6. WBC;
7. safety;
8. motor command;
9. independent logging and visualization.

**The RT (WBC) thread never blocks on:**
- the MPC or the GPU;
- logging, visualization or disk;
- network reconnection;
- unbounded mutexes.

**Handoffs:**
- **Triple buffers** with an atomic index exchange (acquire/release). Each slot has exactly one owner at a time, which satisfies the C++ memory model by construction.
- **Bounded SPSC rings** for logs.
- **No seqlock over non-atomic Eigen data.**
- Validated with ThreadSanitizer and stress tests.

**Threads and allocation:**
- Each computational thread has its own `pinocchio::Data`.
- Everything is preallocated at init. `EIGEN_RUNTIME_NO_MALLOC` and a malloc-counter test guard the RT path.
- Two schedulers run the same controller code:
  - **lockstep** — deterministic, simulated MPC latency, faster than real time;
  - **realtime** — threads and wall clock.

**Checks:**
- timestamp consistency;
- stale observations and stale policies;
- policy lifetime;
- missed deadlines;
- solver and communication failures.

**MPC computation (status 2026-12-14, D-053):** the MPC worker may use a persistent pool of helper threads for stage-local
work (`mpc.threads`); results are bitwise equal to the serial path. Deadline accounting runs on the monotonic clock from the
request stamp; policies are on time, late (activated within `mpc.max_policy_lateness`), expired (never activated) or
rejected. The MPC thread makes no heap allocation per warm request. Laptop numbers only; the Jetson is unmeasured.

**Limits on claims and changes:**
- Hard real-time is never claimed because of SCHED_FIFO or affinity; only measured timing is reported.
- **No kernel changes, privileged scheduler changes, CPU isolation or GPU clock changes without approval.**

## 9. Safety supervisor
**Independence.** It does not depend on the MPC, the GPU or the WBC solver. **Hardware actuation is disabled by default**, and no development agent ever executes physical actuation.

**Checks:**
- joint position and velocity limits;
- **total-torque** limits (§6.7) and torque-rate limits;
- sensor validity;
- communication watchdogs;
- policy validity;
- WBC feasibility (status and residuals);
- solver failure;
- base orientation;
- emergency transitions.

**Ankle limits.** Configuration-dependent ankle limits and PR-mode behavior are investigated (conservative limits until then).

**Fallbacks** depend on the robot state and the contact mode. Examples:
- no double-support controller is engaged while in single support or after unexpected contact loss;
- a single-support fallback holds the current support.

No fallback (zero torque, gravity compensation, joint hold, damping) is assumed universally safe; each is validated independently.

## 10. Dependencies and reproducibility
**`uv.lock` pins the build-time environment** for both x86_64 and aarch64:
- CMake ≥ 3.28 (pinned 4.5.1) and Ninja;
- libpinocchio 4.1.0 and its cmeel dependencies;
- Eigen, which must match the Eigen the wheel was built against (checked in M0);
- ProxSuite.

Python is never used at runtime.

**Pinned outside uv:**
- **In CMake**, by git SHA or URL+SHA256: BLASFEO 0.1.4.3, HPIPM 0.1.4, MuJoCo 3.17.0 (prebuilt tarball), GoogleTest.
- yaml-cpp is pinned later, when config files are needed.
- **Unitree SDK2** @21d0a3b, linked only by `io/unitree`, against its bundled DDS 0.10.2.
- **CUDA** is optional (`HC_WITH_CUDA`, off by default). On the laptop it comes from an NVIDIA toolkit installed in user space or via apt (sudo requires approval); on the Jetson, from JetPack. CMake asserts the version.

**Jetson build** is native, with the same lock:
- `uv sync --locked`, online or from a prepared wheel cache;
- prefetched sources with `FETCHCONTENT_FULLY_DISCONNECTED`;
- gcc 9 compatibility checked in M0 or as soon as access exists.

**Robot files:** rev_1_0 URDF and MJCF from unitree_rl_gym @276801e (BSD-3, license kept). Meshes (~52 MB) are not committed. CMake fetches the pinned archive by URL + SHA-256 whenever MuJoCo is enabled, because 20 mesh geoms are collision geoms.

## 11. Repository organization
Directories and abstractions are created only when needed; there is no empty scaffolding.

**Layout** (owner decision 2026-12-13, D-023). The naming follows legged_control (Qiayuan Liao), with the `humanoid_` prefix, inside **one standalone CMake project**: no ROS package structure, no catkin.
- Each module is a top-level directory with `include/<module>/`, `src/` and `CMakeLists.txt`, and builds one library target with the module's name.
- Headers are included as `"<module>/<file>.hpp"`.
- The C++ namespace stays `hc` (sub-namespaces unchanged).
- A module is created only when it contains actual functionality.

| module | responsibility | status |
|---|---|---|
| `humanoid_optimization` | robot-independent numerical solvers: `ocp/` (OCP-QP data, KKT checker, equality projection, scaling, `NonlinearOcp`, SQP) and `qp/` (HPIPM backends); experimental O2 as the separate target `humanoid_optimization_nlp_ipm` | exists |
| `humanoid_model` | Pinocchio robot model, frames, limits, conventions | exists |
| `humanoid_contact` | contact geometry and wrench cones | exists |
| `humanoid_interface` | OCP formulations for the robot (kinematic-centroidal `CentroidalOcp`) | exists |
| `humanoid_mpc` | MPC execution: warm starting, policy generation and management | when first needed |
| `humanoid_wbc` | torque-level whole-body control | when first needed |
| `humanoid_estimation` | state estimation | when first needed |
| `humanoid_controllers` | controller composition (MPC + WBC + safety per tick) | when first needed |
| `humanoid_planning` | references and contact schedules | when first needed |
| `humanoid_safety` | safety supervisor (§9) | when first needed |
| `humanoid_mujoco` | direct MuJoCo simulation backend (simulation only) | when first needed |
| `humanoid_hw` | Unitree SDK2 I/O | when first needed |
| `humanoid_common` | shared types (observations, commands, time) | when first needed |
| `humanoid_examples/humanoid_g1/` | G1 robot description (URDF, MJCF, provenance) and robot-specific configuration | exists (description) |

Plus `tests/` (one subdirectory per module, `smoke/` and the shared `support/` library) and `bench/`.

**Dependency graph** (current, then planned):
```
humanoid_optimization (Eigen, HPIPM) <- humanoid_interface -> humanoid_model (Pinocchio), humanoid_contact (Eigen)
planned: humanoid_mpc -> humanoid_interface, humanoid_optimization;  humanoid_wbc -> humanoid_model, humanoid_contact, dense QP;
         humanoid_controllers -> mpc, wbc, estimation, safety;  humanoid_mujoco and humanoid_hw implement the robot I/O
```
Control libraries never link MuJoCo or Unitree SDK2.

**Style:** composition and concrete classes; no plugin systems, factories, global state or duplicate state representations. There is **one** configuration system: minimal INI-style files (D-026; YAML was planned but not needed). Mathematical formulation lives separately from numerical solvers. MPC and WBC are each independently executable and testable.

## 12. Validation policy
**Acceptance-criterion classes:**
- **[C]** correctness requirement (blocking);
- **[S]** safety limit (blocking);
- **[T]** engineering target (desirable, justified against the deadline; a miss is documented);
- **[R]** research comparison;
- **[M]** measured result.

**Tolerances** are scale-aware: |a − b| ≤ atol + rtol·max(|a|, |b|), justified per quantity. Pinocchio–MuJoCo discrepancies must be *explained*, e.g. by MJCF rounding, armature, or contact modeling; machine precision is not required.

**Logs record:**
- git SHA;
- dependency versions;
- model revision;
- config;
- seed;
- hardware;
- timing;
- solver status;
- residuals;
- failure reasons.

No result is ever reported without being run.

## 13. Hardware deployment strategy
Every physical step requires **explicit authorization** and lab safety measures. I never execute actuation.

**Sequence:**
1. Read-only Jetson inspection, run by the user.
2. Jetson benchmarks with binaries that **do not link SDK2**, so they cannot command motors.
3. SDK2 against unitree_mujoco. Simulator success is not proof of firmware compatibility.
4. Robot read-only observation: model revision, signs, IMU axes, offsets.
5. Supported (gantry) sequence: damping → low-gain posture → gravity comp → supported standing → weight shift → unsupported balance (only when authorized) → stepping → walking.

**Launch gate.** `run_sdk2` refuses to start without all of:
- `--hardware --i-understand`;
- a config hash;
- a matching mode_machine and model checksum;
- interactive confirmation.

## 14. Risks and mitigations
| Risk | Mitigation |
|---|---|
| GPU gives no single-problem gain | End-to-end gate on the Jetson; move to batched workloads; CPU stays primary |
| Jetson CPU too slow for the 23-joint MPC at 50 Hz | N=25 / 40 ms, partial condensing, iteration caps; legs-only only as a documented alternative |
| JetPack 5 / CUDA 11.4 | C++17 kernels; two documented branches; no image changes without approval |
| Weak FP64, FP32 IPM | Mixed precision + refinement; FP64 residual checks; no fast-math by default |
| Non-RT Jetson jitter | Measure; propose isolation or RT kernel only with approval |
| Model/hardware revision mismatch | Model checksum + mode_machine + read-only checks; no inference from the simulator alone |
| Straight-knee rank loss | References, bounds, rank check, regularization, test |
| Ankle PR-mode limits | Conservative limits; investigate |
| `tau_est` quality | Not used until characterized |
| DDS latency | Timestamps, histograms, watchdogs |
| Laptop power states | Record state; never change clocks without approval; Jetson decisive |
| Wheel contents/ABI | First M0 check; source-build fallback |
| Frame/quaternion bugs | Single convention; converter tests |
| Silent constraint dropping | Consumer assertion + per-group residual logs |
| Contact-mode mismatch | Policy invalidation, replanning, contact-aware fallbacks |

## 15. Milestones and acceptance criteria
Each milestone follows the same loop:
1. objective;
2. math derivation;
3. smallest useful implementation;
4. build;
5. tests;
6. numerical inspection;
7. benchmark;
8. fixes;
9. documentation;
10. scoped commit.

A milestone does not advance with unresolved [C] or [S] failures.

**M0 — Environment and feasibility**
- [C] `uv sync --locked` and a clean CMake configure/build with pinned dependencies.
- [C] Smoke tests pass:
  - Pinocchio loads G1 rev_1_0 (nq=30, nv=29, 23 actuated);
  - MuJoCo loads and steps the rev_1_0 MJCF with the pinned meshes (nq=30, nv=29, nu=23; 47 mesh geoms, 20 of them collision geoms);
  - HPIPM solves a small OCP-QP that matches an independent dense KKT solve, with scale-aware tolerance;
  - ProxQP links and solves.
- [M] CPU and GPU microbenchmarks, with hardware state recorded.
- [M] Verified facts and unresolved hardware assumptions documented. Jetson facts are recorded or listed as a blocker, without blocking.

**M1 — Minimal CPU optimization**
- [C] SQP + HPIPM on a small constrained nonlinear OCP:
  - equality and inequality handling verified;
  - agreement with ProxQP-sparse on the same QPs, and against an independent NLP reference;
  - convergence statuses distinguished.
- [M] Synthetic humanoid-sized OCP-QPs: (35, 35) and (24, 24), N ∈ {10, 25, 50, 100}. Median, P95, P99 and max over ≥ 10⁴ solves.
- [M] Preliminary GPU feasibility experiments only, clearly labeled as microbenchmarks.

**M2 — Robot model validation**
- [C] Dimensions and joint/frame mappings.
- [C] Pinocchio vs MuJoCo agreement within justified scale-aware tolerances: kinematics, M, b, CoM, centroidal momentum. Every discrepancy is explained.
- [C] Model-revision check.
- [C] Configuration/velocity converter round trips.
- [C] Validated and documented, model side (hardware side in M12/M13):
  - joint names, slot mappings and joint directions;
  - joint position offsets (zero conventions);
  - torque signs;
  - velocity conventions;
  - IMU frames;
  - inertial parameters and armature;
  - actuator transmission assumptions (incl. ankle PR mode);
  - contact geometry.

**M3 — MuJoCo simulation runtime**
- [C] Direct MuJoCo RobotIO.
- [C] Bitwise-identical logs for equal seeds.
- Headless mode, with optional visualization.
- Motor-command emulation and hardware-equivalent sensors.
- [T] ≥ 5× real time headless.
- [C] PD standing.

**M4 — Whole-body control**
- Behaviors: gravity comp, double-support standing, squat, weight shift, single-leg balance, upper-body posture, arm motion while standing, disturbance rejection. All on ground truth, with hand-made references.
- [C] Dynamics and constraint residuals within tolerance.
- [C] Arm-motion momentum effects verified.
- [M]/[T] Solver benchmark and choice. WBC P99 measured against the 2 ms deadline; 0.5 ms is a target.

**M5 — State estimation**
- [C] IMU and contact conventions validated.
- [M] Errors vs ground truth.
- [C] All M4 demos repeated on the estimated state, with no ground truth in the loop.

**M6 — Centroidal dynamics and derivatives**
- [C] 23-joint model.
- [C] Manifold integration.
- [C] FD-validated derivatives.
- [C] Contact constraints and wrench transformations.
- [M] Conditioning near singularities.
- [M] Per-stage timing.

**M7 — CPU centroidal MPC + WBC**
- [C] Full OCP with nonlinear residual checks, policy acceptance, and the policy interface to the WBC.
- Demonstrations: MPC standing, weight shift, disturbance rejection.
- [R] Push-recovery comparison against WBC-only.
- [T] 50 Hz on the target, with the Jetson flagged if unavailable.

**M8 — Asynchronous execution**
- [C] Independent threads with safe handoffs (TSan clean).
- [C] Validity and deadline checks.
- [C] Fault injection yields documented transitions.
- [M] Timing.
- [C] 0 RT allocations.
- Finite-run results are not hard real-time guarantees.

**M9 — CPU locomotion**
- Contact schedules, swing planning, footsteps, touchdown/liftoff.
- [T] Forward, lateral, turn and stop.
- [C] Contact-mismatch handling verified.

**M10 — GPU acceleration** (profiling-driven)
- GRiD or custom dynamics, batched linearization, KKT/Riccati, mixed precision.
- Complete-pipeline comparison on the Jetson, including concurrent WBC timing.
- Go/no-go documented, with batched workloads as the alternative.

**M11 — Robustness and deployment preparation**
- Perturbation axes:
  - mass, inertia and CoM variation;
  - friction;
  - sensor noise and bias;
  - actuator and communication delay;
  - torque limits;
  - contact loss;
  - solver failure, GPU failure and thermal throttling.
- [M] Full success curves and failure conditions.

**M12 — SDK2 and hardware-equivalent simulation**
*Status 2026-12-15: implemented and checked on loopback DDS against a simulated robot (D-067, PROGRESS). Open: everything that only the robot can answer (`docs/HARDWARE_READONLY.md`), the launch gate, real-time priority.*
- [C] SDK2 RobotIO.
- [C] DDS compatibility.
- [C] Maps and semantics: joint directions, position offsets, torque signs, velocity conventions, IMU frames, motor-command semantics (combined PD + feedforward), actuator limits, timestamps.
- [C] Independent CRC test.
- [C] Watchdogs.
- [M] Latency.

**M13 — Physical deployment**
- Individually authorized tests following §13.
- Each test has documented acceptance criteria and safety gates.

**M14 — Research extensions**, after hardware-validated locomotion:
- reaching while walking;
- whole-body environmental contacts;
- object carrying;
- sliding contacts;
- contact-force regulation;
- dynamic contact selection;
- learning-assisted references;
- parallel contact hypotheses;
- optional full-order MPC.

## 16. Open unknowns
- **Jetson:**
  - JetPack/CUDA, gcc and core count;
  - FP64 rate;
  - network access.
- **Robot hardware:**
  - the robot's revision;
  - motor PD rate;
  - PR-mode gain space;
  - firmware handling of CRC and invalid slots;
  - real sole geometry.
- **Model and sensor parameters:**
  - armature values (the URDF has none; the simulator's 0.01 is not identified);
  - `tau_est` quality;
  - LowState rate and latency.

## 17. Autonomy and approvals
**Proceeding without asking:** ordinary software decisions, file creation, builds, local tests and local commits.

**Asking first:**
- consequential architectural changes;
- privileged system changes (sudo, kernel, scheduler, CPU isolation, GPU clocks);
- Jetson vendor-image changes;
- destructive operations;
- remote pushes or publication;
- **any physical actuation**.

Blockers are documented and work continues on independent tasks.
