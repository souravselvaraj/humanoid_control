# Architecture

This describes what exists now. The target architecture is in PLAN.md (§5 module responsibilities, §8 real-time, §11 repository organization). This file grows as modules are implemented.

## Repository layout (D-023)
One standalone CMake project. Module naming follows legged_control (`humanoid_` prefix), but with no ROS package structure.
- Every module is a top-level directory `humanoid_<name>/` with `include/humanoid_<name>/`, `src/` and `CMakeLists.txt`.
- Each module builds one library target with the module's name. A target exposes only its own `include/`, so the dependency graph is enforced by CMake.
- The C++ namespace is `hc`.
- Modules are created only when they contain functionality; PLAN.md §11 lists the planned ones.

```
CMakeLists.txt, CMakePresets.json   one project; presets dev / release / release-cuda / tsan
pyproject.toml, uv.lock             pinned build-time environment (CMake, Ninja, cmeel C++ wheels)
cmake/Dependencies.cmake            pinned FetchContent: BLASFEO, HPIPM, MuJoCo 3.17.0, unitree_rl_gym meshes, GoogleTest
cmake/Cuda.cmake                    optional CUDA (HC_WITH_CUDA), sm_120 laptop / sm_87 Orin, no fast-math
scripts/fetch_cuda_redist.sh        user-space CUDA 12.9.1 for the laptop (SHA-256 verified)

humanoid_common/                    header-only, robot-independent: types.hpp (JointState, ImuMeasurement, RobotObservation,
                                    MotorCommand, RobotState [estimated | ground truth], ContactState), robot_io.hpp
                                    (RobotIO interface), motor_law.hpp, config.hpp (INI-style files, merge; D-026),
                                    triple_buffer.hpp (lock-free SPSC handoff, D-038), worker_pool.hpp (persistent
                                    fork-join pool for stage-local MPC work: deterministic stage assignment, bounded spin
                                    then sleep, request-scoped hold, clean shutdown; D-053)
humanoid_optimization/              robot-independent numerical optimization (Eigen, HPIPM; no Pinocchio, no MuJoCo)
  include/humanoid_optimization/ocp/  ocp_qp.hpp            OcpQp (structured QP, masks, soft rows, eliminated x0),
                                                            OcpQpSolution, StageView/SolutionView, KktChecker
                                      nonlinear_ocp.hpp     NonlinearOcp interface (manifold ops, stage evaluation)
                                      equality_projection   O1: input-equality elimination (pivoted QR), primal/dual
                                                            recovery (MATHEMATICS §6)
                                      qp_scaling            structure-preserving Ruiz scaling (optional, off; §7)
                                      sqp_solver            multiple-shooting SQP: GN + LM, l1-merit line search
                                                            (optional: full-step RTI), RTI / adaptive budget, timings
                                      nlp_ipm_solver        EXPERIMENTAL, frozen (O2, D-021): NLP interior point (§8)
  include/humanoid_optimization/qp/   hpipm_ocp_solver      OcpQpBackend interface + preallocated HPIPM backend
                                      projected_hpipm_solver  O1 backend: projection + HPIPM (in-place re-creation)
                                      scaled_backend        scaling decorator over either backend
humanoid_model/                     robot_model (Pinocchio: G1 rev_1_0, dimension asserts, sole frames, URDF limits,
                                    standing configuration), conventions (quaternion xyzw <-> wxyz)
humanoid_contact/                   wrench_cone: 16-row rectangular-sole cone (friction pyramid, CoP, torsion)
humanoid_interface/                 centroidal_ocp: CentroidalOcp : NonlinearOcp, the kinematic-centroidal G1 problem
                                    (one pinocchio::Data per stage; per-stage footholds, swing targets, normal-force
                                    ceilings; LIP input reference; MATHEMATICS §9, §14)
humanoid_planning/                  gait_planner: contact schedule (event-based touchdown), footholds (in place / walking),
                                    swing trajectories with heading rate, LIP/DCM CoM reference (D-033; MATHEMATICS §14)
humanoid_mpc/                       centroidal_mpc (O1 full-step RTI runner; warm start shifted by elapsed time, re-seed
                                    only after unusable iterates; plan-fault injection), plan_gate (the one publication
                                    gate: finiteness, initial state, defects of every stage, physical rows of the sampled
                                    stages; D-041), policy (time-indexed policy, allocation-free sampler; §14)
humanoid_estimation/                kinematic_kf: contact-aided linear KF (encoders, IMU, kinematics; time stamps, input
                                    checks, innovation gate, contact confidence; D-034, D-040, §12)
humanoid_safety/                    safety_supervisor: checkpoints (observation, state, command), torque clamp/rate,
                                    fallback/damping modes (D-035, D-040, §13)
humanoid_wbc/                       whole-body controller: lexicographic_solver (strict / weighted levels, rank-revealing
                                    null spaces; MATHEMATICS §11), whole_body_controller (dynamics, contacts on any frame,
                                    cones, torque limits, viability; independent verification; per-contact-pattern workspaces,
                                    prewarm(): no allocation in the control loop, D-045), task.hpp/tasks.hpp (frame
                                    position/orientation, CoM, momentum, posture subset, wrench, torque, acceleration)
humanoid_controllers/               wbc_demo_controller: WBC demos with independent references (M4); mpc_wbc_controller:
                                    planner + MPC + WBC, lockstep or realtime (MPC worker thread, triple buffers; D-038);
                                    control_loop: THE operational tick (observation check -> estimator -> state check ->
                                    controller -> supervisor; D-040); contact_confidence (estimator weighting)
humanoid_mujoco/                    SIMULATION ONLY (links MuJoCo): mujoco_model (load the MJCF with the fetched meshes),
                                    state_map (Pinocchio <-> MuJoCo coordinates by joint name; T(q); armature copy;
                                    MATHEMATICS §10), simulator (lockstep plant: motor law per physics step, delays,
                                    noise, plant mismatch (mass scale, torso CoM), ground truth, pushes, qpos log; D-028),
                                    MujocoRobotIO : common::RobotIO
humanoid_hw/                        Unitree G1 hardware interface (M12, D-067; SIMULATION ONLY so far):
                                    wire (byte images of LowCmd/LowState, CRC-32, motor slots by joint name),
                                    state_receiver (LowState -> RobotObservation, named faults, stream timing),
                                    command_certifier (independent last check of the packed bytes; fault -> damping, latched),
                                    deployment (frozen configuration directory, SHA-256 manifest),
                                    tick_pacer (when the control loop runs), joint_guide (read-only session);
                                    launch_gate (D-074: RobotNetwork, RobotLink, the gate's pure checks), posture and handover
                                    (D-075: the posture stage, single-joint tests, the supported start's state table);
                                    with HC_WITH_SDK2: low_state_observer, publisher_watch (read-only), low_cmd_channel (loopback only),
                                    dds_robot_io : common::RobotIO (receive / control / writer threads)
apps/g1_hw_observe.cpp              read-only report on rt/lowstate (links no motor-command code)
apps/g1_dds_plant.cpp               MuJoCo G1 behind Unitree's DDS topics, real time, loopback
apps/g1_dds_control.cpp             MPC + WBC + EKF + supervisor over DdsRobotIO, loopback; links no simulator
apps/g1_sim.cpp                     G1 in MuJoCo: PD fixture or WBC demos (ground truth or --estimator kf, supervisor)
apps/g1_mpc_sim.cpp                 G1 in MuJoCo with MPC + WBC: gaits, --realtime, --estimator kf, fault injection
apps/{sim_config,estimation_eval,safety_app}.hpp   shared app helpers (plant options, estimator errors, supervisor)
scripts/                            wbc_demo_matrix, wbc_push_matrix, mpc_walk_matrix, mpc_push_comparison, robustness_sweep
humanoid_examples/humanoid_g1/
  description/                      rev_1_0 URDF + MJCF (byte-identical to upstream), SOURCE.md provenance, license
  config/simulation.conf            robot, standing posture, plant options, PD fixture gains
  config/wbc.conf, wbc_weighted.conf  WBC levels, weights, gains (hierarchical / weighted)
  config/mpc.conf                   MPC, gait and policy settings (merged over a WBC configuration)
  config/profile_c.conf             overlay for walking faster than 0.1 m/s (D-060; not the default)
  deployment/laptop_v1/, laptop_v2/ frozen conservative configurations with manifest (D-067, D-070)
tools/replay.py                     OPTIONAL (uv group viz): render/view qpos logs with MuJoCo 3.17.0 (D-027)

tests/                              one GoogleTest executable per file, by module:
  smoke/                            dependency smoke tests (Pinocchio, HPIPM vs ProxQP + KKT certificate, MuJoCo)
  humanoid_optimization/, humanoid_model/, humanoid_contact/, humanoid_interface/, humanoid_mujoco/ (M2 agreement),
  humanoid_wbc/, humanoid_planning/, humanoid_mpc/, humanoid_estimation/, humanoid_safety/, humanoid_common/,
  humanoid_controllers/ (MuJoCo closed loops: WBC, MPC stand/walk, fallback, RT allocation, realtime/TSan)
  tsan.supp                         ThreadSanitizer suppressions (MuJoCo internals only)
  support/                          humanoid_test_support: test problems (QP-as-NLP, pendulum, SO(3), relaxed
                                    barrier O3), random structured QPs, dense reformulation, FD checks, malloc counter
bench/                              M0 micro-benchmarks, M1 solver studies, G1 standing comparison
```

**Library targets and dependencies**
```
humanoid_optimization            PUBLIC Eigen; PRIVATE HPIPM, BLASFEO
humanoid_optimization_nlp_ipm    -> humanoid_optimization          (experimental O2, frozen; separate target)
humanoid_model                   PUBLIC Pinocchio, Eigen
humanoid_contact                 PUBLIC Eigen
humanoid_interface               -> humanoid_model, humanoid_contact, humanoid_optimization
humanoid_wbc                     -> humanoid_optimization (dense QP: HPIPM, ProxQP), humanoid_model, humanoid_contact, humanoid_common
humanoid_planning                PUBLIC Pinocchio (SE3 only)
humanoid_mpc                     -> humanoid_interface, humanoid_planning, humanoid_optimization, humanoid_model
humanoid_estimation              -> humanoid_model, humanoid_common
humanoid_safety                  -> humanoid_common, Eigen (independent of MPC/WBC by design)
humanoid_controllers             -> humanoid_wbc, humanoid_mpc, humanoid_planning, humanoid_estimation, humanoid_safety, humanoid_model,
                                    humanoid_common, Threads
humanoid_common                  INTERFACE Eigen (header-only); humanoid_optimization links it (and Threads) for the pool
humanoid_mujoco                  PUBLIC humanoid_common, MuJoCo, Pinocchio, Eigen (HC_WITH_MUJOCO; never linked by control libraries)
humanoid_hw                      -> humanoid_common (no SDK, no network)
humanoid_hw_observer             -> humanoid_hw; PRIVATE unitree_sdk2 (HC_WITH_SDK2; no LowCmd code)
humanoid_hw_command              -> humanoid_hw_observer; PRIVATE unitree_sdk2 (HC_WITH_SDK2; loopback only)
humanoid_hw_ownership            -> humanoid_hw_command; PRIVATE unitree_sdk2 (D-073, D-074: CheckMode-only query, LowCmd listener,
                                    damping-only sender, OwnershipMonitor; transmit on loopback only without a permission)
humanoid_hw_simulated            -> humanoid_hw_ownership (D-074: simulated motion_switcher and foreign controller; plant and tests only)
humanoid_hw_robot_link           -> humanoid_hw (ROBOT BUILD ONLY, HC_ROBOT_NETWORK: openRobotNetwork, grantRobotLink; D-074)
g1_stage2a_damping, g1_hw_ownership -> humanoid_hw_ownership, humanoid_model (no controller, MPC, WBC, estimator, simulator)
g1_posture                       -> humanoid_hw_ownership, humanoid_model (D-075: stages 2b and 3; no controller, MPC, WBC, estimator)
g1_commissioning_sim             -> the controller, the simulator, humanoid_hw (D-075: the commissioning sequence, lockstep; no SDK)
g1_stage2a_damping, g1_posture, g1_dds_control -> humanoid_hw_robot_link in the robot build only: --hardware behind the launch gate
                                    (humanoid_hw/launch_gate.hpp; docs/ROBOT_BUILD.md)
humanoid_warnings                INTERFACE: warning flags for our own targets only
humanoid_test_support            (tests and benchmarks only) -> humanoid_optimization
```
- The QP backends share one interface, `qp::OcpQpBackend` (two real implementations plus the scaling decorator). They return the solution of the full QP, so the independent KKT check is the same for all.
- No control library links MuJoCo or Unitree SDK2.
- `HC_G1_DESCRIPTION_DIR` (compile definition for tests and benchmarks) points to `humanoid_examples/humanoid_g1/description`.

## Build configuration rules
- **C++17 only** (D-003). CUDA is optional and off by default.
- **No `-march=native`** (D-007): the prebuilt libpinocchio is compiled for the baseline ISA.
- **`EIGEN_DONT_PARALLELIZE` everywhere** (D-008): Pinocchio's target propagates `-fopenmp`.
- **MuJoCo is linked only by simulation code and tests**, never by control libraries.
- **Unitree SDK2** (M12; `HC_WITH_SDK2`, pinned by SHA-256 in `cmake/UnitreeSdk2.cmake`) is linked only by `humanoid_hw_observer`, `humanoid_hw_command` and the programs on them. **Benchmark binaries never link SDK2**, so they cannot command motors.
- **The CUDA runtime is linked statically.**

## Presets
| preset | purpose |
|---|---|
| `dev` | RelWithDebInfo; daily development and tests |
| `release` | `-O3`; benchmarks without CUDA |
| `release-cuda` | `release` with `HC_WITH_CUDA=ON`, using the toolkit from `scripts/fetch_cuda_redist.sh` |
| `release-sdk2` | `release` with `HC_WITH_SDK2=ON`: the DDS side of the hardware interface (M12) |

## Control over DDS (M12, D-067)
```
 robot or g1_dds_plant            SDK receive thread          control thread (2 ms, on arrival)        writer thread
 rt/lowstate  ------------------> StateReceiver ---------+--> read -> ControlLoop::tick -> write --+
                                   (faults, timing)      |    (estimator, MPC+WBC, supervisor)     |   triple buffer, semaphore
                                                         +---------------- state image ------------+-> CommandCertifier -> DDS
 rt/lowcmd    <----------------------------------------------------------------------------------------- certified, or damping
```
- The control thread exchanges triple buffers only: no DDS call, no allocation, no lock.
- **Pacing (`TickPacer`, D-067).** The robot's clock sets the rhythm. Every tick belongs to a 2 ms slot of the arrival schedule, which follows the arrivals slowly; it starts on the slot's state, or 1 ms after its expected time on the newest one there is. Slots gone by are skipped, never caught up. Controller time is the schedule, on the same host clock as the observations and the supervisor.
- The writer owns the certifier and the publisher. A command is judged by its own time stamp, so a control thread that stops ends in damping after 10 ms; so does a state stream that stops, repeats itself or fails its checks. The certifier stays there until it is armed again.
- `PublisherWatch` (DDS discovery, no message type) counts the publishers on `rt/lowcmd`: the controller does not arm, and disarms, while anyone else is one.
- It starts only upright, still, in the standing posture, without motor faults, on a steady stream of 500 states per s (or a multiple), and on a laptop whose tasks do not wait for a CPU.
- The program's end, an interrupt, SIGTERM or a closed terminal included, sends damping last. A killed process cannot; what the firmware does then is unknown.

## MPC execution and timing (D-053)
- **Threads.** The control (RT) thread runs the 500 Hz tick; the MPC worker runs `CentroidalMpc::update` on the latest request (triple buffers, D-038); with `mpc.threads > 1` the worker is the caller of a persistent `common::WorkerPool` whose helpers run the stage-local regions of each request (evaluation, linearization, equality projection and recovery, KKT check, gate evaluations). The HPIPM Riccati recursion stays on the worker. Helpers spin while a request is in flight (`pool_hold`) and sleep between requests. Thread affinity is optional and unprivileged (`--cpu-rt`, `--cpu-mpc`, `mpc.thread_cpus`).
- **Determinism.** Each stage writes only its own storage; every cross-stage reduction runs afterwards in stage order, so any thread count gives bitwise the serial result.
- **Timing.** Every request carries monotonic stamps: request (RT thread), worker start, solve done, output published, received (RT thread), activated. `MpcTickInfo::phases` splits the computation (measured state, shift, planner sampling, reference inputs, configuration, SQP phases, gate, copy). `g1_mpc_sim --mpc-timing-csv` writes them; `scripts/mpc_timing_report.py`, `mpc_latency_protocol.py` and `mpc_latency_summary.py` analyse them.
- **Deadline handling.** Adaptive RTI counts its deadline from the request stamp; the control thread classifies each output as on time, late (activated on receipt within `max_policy_lateness`), expired (never activated) or rejected (`mpc::classifyArrival`).
