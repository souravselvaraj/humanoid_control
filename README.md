# humanoid_control

A ROS-free, research-oriented humanoid control framework: centroidal nonlinear MPC plus a torque-level whole-body controller. It uses Pinocchio, HPIPM/BLASFEO, MuJoCo, C++17 and optional CUDA. The initial target is the **Unitree G1 EDU 23-DoF**; deployment will be on the robot's onboard Jetson.

**Status:** Milestone 0 (environment and feasibility) is complete on the development laptop. No controller code exists yet. See `PLAN.md` for the plan and `docs/PROGRESS.md` for status.

## Build (Linux x86_64; aarch64 planned for Jetson)
Prerequisites: gcc ≥ 9, [uv](https://docs.astral.sh/uv/), network access for the first configure. FetchContent downloads pinned sources and the MuJoCo/mesh archives.

```bash
uv sync --locked                              # pinned CMake, Ninja, Pinocchio, Eigen, ProxSuite (build-time only)
uv run --locked cmake --preset dev            # configure (fetches BLASFEO, HPIPM, MuJoCo, GoogleTest, G1 meshes)
uv run --locked cmake --build --preset dev
uv run --locked ctest --preset dev
```

Optional CUDA on the laptop needs no sudo:
```bash
scripts/fetch_cuda_redist.sh                  # CUDA 12.9.1 nvcc/cudart/CCCL into .toolchains/ (SHA-256 verified)
uv run --locked cmake --preset release-cuda && uv run --locked cmake --build --preset release-cuda
```

Microbenchmarks: `build/release-cuda/bench/bench_m0_cpu [cpu]` and `build/release-cuda/bench/bench_m0_gpu`.

## Documentation
| File | Contents |
|---|---|
| `PLAN.md` | Architecture, mathematics overview, milestones and acceptance criteria |
| `docs/DECISIONS.md` | Decisions with evidence and rejected alternatives |
| `docs/MATHEMATICS.md` | Conventions and derivations |
| `docs/ARCHITECTURE.md` | Current code structure |
| `docs/PROGRESS.md` | Milestone status |
| `docs/BENCHMARKS.md` | Measured results only |

## Safety
Hardware actuation is disabled by default. No software in this repository is run on the physical robot without explicit, per-test authorization by the robot's operator (PLAN.md §13).

## Third-party material
- `robots/g1_23dof/`: Unitree G1 model files, BSD-3-Clause (see `robots/g1_23dof/LICENSE.unitree` and `SOURCE.md`).
- All other dependencies are fetched at build time and not redistributed here. Their licenses are listed in `docs/DECISIONS.md`.
