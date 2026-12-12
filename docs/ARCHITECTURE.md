# Architecture

This describes what exists now. The target architecture is in PLAN.md (§5 module responsibilities, §8 real-time, §11 repository organization). This file grows as modules are implemented.

## Current state (M0)
```
pyproject.toml / uv.lock     pinned build-time environment (CMake, Ninja, cmeel C++ wheels)
cmake/Dependencies.cmake     pinned FetchContent: BLASFEO, HPIPM, MuJoCo 3.17.0, unitree_rl_gym meshes, GoogleTest
cmake/Cuda.cmake             optional CUDA (HC_WITH_CUDA), sm_120 laptop / sm_87 Orin, no fast-math
scripts/fetch_cuda_redist.sh user-space CUDA 12.9.1 for the laptop (SHA-256 verified)
robots/g1_23dof/             rev_1_0 URDF + MJCF (byte-identical to upstream), provenance, license
tests/smoke/                 dependency smoke tests (Pinocchio, HPIPM vs ProxQP + KKT certificate, MuJoCo)
bench/                       M0 microbenchmarks (CPU dense + Pinocchio kernels; GPU overheads)
```
## Current state (M1): robot-agnostic optimal-control layer
```
src/ocp/ocp_qp.{hpp,cpp}        OcpQp (structured QP, masks, soft rows, eliminated x0), OcpQpSolution,
                                KktChecker (independent, allocation-free), maskDependentEqualityRows
src/qp/hpipm_ocp_solver.{hpp,cpp}  HpipmOcpSolver: preallocated HPIPM backend, input validation,
                                x0 elimination, primal warm start, Riccati accessors
src/ocp/nonlinear_ocp.hpp       NonlinearOcp interface (manifold ops, stage evaluation)
src/ocp/sqp_solver.{hpp,cpp}    SqpSolver: multiple shooting, GN + LM, l1-merit line search, QP vs NLP
                                convergence, full SQP and RTI, timing breakdown, allocation-free
tests/support/                  test problems (QP-as-NLP with optional nonlinearity, pendulum, SO(3)),
                                random structured QPs, dense reformulation, QP transforms, malloc counter
bench/                          M0 micro-benchmarks; M1 QP sweep, profile (A/B/C), pendulum cases/closed loop
```
Library dependencies: `hc_ocp` (Eigen) ← `hc_qp_hpipm` (HPIPM, BLASFEO) ← `hc_sqp`. None of them depends on Pinocchio or MuJoCo. Further modules are created when first needed (PLAN.md §11).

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
