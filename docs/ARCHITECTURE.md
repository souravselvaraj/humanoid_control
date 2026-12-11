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
There are no `src/` modules yet. They are created when first needed (PLAN.md §11), starting with M1 (`src/ocp`, `src/qp`) and M2 (`src/core`, `src/model`).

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
