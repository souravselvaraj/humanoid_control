# Architecture

This describes what exists now. The target architecture is in PLAN.md (§5 module responsibilities, §8 real-time, §11 repository organization). This file grows as modules are implemented.

## Repository layout (D-023)
One standalone CMake project. Module naming follows legged_control (`humanoid_` prefix), but with no ROS package structure.
- Every module is a top-level directory `humanoid_<name>/` with `include/humanoid_<name>/`, `src/` and `CMakeLists.txt`.
- Each module builds one library target with the module's name. A target exposes only its own `include/`, so the dependency graph is enforced by CMake.
- The C++ namespace is `hc`.
- Modules are created only when they contain functionality; PLAN.md §11 lists the planned ones.

```
CMakeLists.txt, CMakePresets.json   one project; presets dev / release / release-cuda
pyproject.toml, uv.lock             pinned build-time environment (CMake, Ninja, cmeel C++ wheels)
cmake/Dependencies.cmake            pinned FetchContent: BLASFEO, HPIPM, MuJoCo 3.17.0, unitree_rl_gym meshes, GoogleTest
cmake/Cuda.cmake                    optional CUDA (HC_WITH_CUDA), sm_120 laptop / sm_87 Orin, no fast-math
scripts/fetch_cuda_redist.sh        user-space CUDA 12.9.1 for the laptop (SHA-256 verified)

humanoid_common/                    header-only, robot-independent: types.hpp (JointState, ImuMeasurement, RobotObservation,
                                    MotorCommand, RobotState [estimated | ground truth], ContactState), robot_io.hpp
                                    (RobotIO interface), motor_law.hpp, config.hpp (INI-style files, D-026)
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
                                    (one pinocchio::Data per stage; MATHEMATICS §9)
humanoid_wbc/                       whole-body controller: lexicographic_solver (strict / weighted levels, rank-revealing
                                    null spaces; MATHEMATICS §11), whole_body_controller (dynamics, contacts on any frame,
                                    cones, torque limits, viability; independent verification), task.hpp/tasks.hpp (frame
                                    position/orientation, CoM, momentum, posture subset, wrench, torque, acceleration)
humanoid_controllers/               wbc_demo_controller: standing demos with independent references (M4); MPC+WBC later
humanoid_mujoco/                    SIMULATION ONLY (links MuJoCo): mujoco_model (load the MJCF with the fetched meshes),
                                    state_map (Pinocchio <-> MuJoCo coordinates by joint name; T(q); armature copy;
                                    MATHEMATICS §10), simulator (lockstep plant: motor law per physics step, delays,
                                    noise, ground truth, pushes, qpos log; D-028), MujocoRobotIO : common::RobotIO
apps/g1_sim.cpp                     headless G1 simulation launcher (config file, disturbances, replay log)
humanoid_examples/humanoid_g1/
  description/                      rev_1_0 URDF + MJCF (byte-identical to upstream), SOURCE.md provenance, license
  config/simulation.conf            robot, standing posture, plant options, PD fixture gains
  config/wbc.conf, wbc_weighted.conf  WBC levels, weights, gains (hierarchical / weighted)
tools/replay.py                     OPTIONAL (uv group viz): render/view qpos logs with MuJoCo 3.17.0 (D-027)

tests/                              one GoogleTest executable per file, by module:
  smoke/                            dependency smoke tests (Pinocchio, HPIPM vs ProxQP + KKT certificate, MuJoCo)
  humanoid_optimization/, humanoid_model/, humanoid_contact/, humanoid_interface/, humanoid_mujoco/ (M2 agreement)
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
humanoid_controllers             -> humanoid_wbc, humanoid_model, humanoid_common
humanoid_common                  INTERFACE Eigen (header-only)
humanoid_mujoco                  PUBLIC humanoid_common, MuJoCo, Pinocchio, Eigen (HC_WITH_MUJOCO; never linked by control libraries)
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
- **Unitree SDK2** (M12) will be linked only by `io/unitree`. **Benchmark binaries never link SDK2**, so they cannot command motors.
- **The CUDA runtime is linked statically.**

## Presets
| preset | purpose |
|---|---|
| `dev` | RelWithDebInfo; daily development and tests |
| `release` | `-O3`; benchmarks without CUDA |
| `release-cuda` | `release` with `HC_WITH_CUDA=ON`, using the toolkit from `scripts/fetch_cuda_redist.sh` |
