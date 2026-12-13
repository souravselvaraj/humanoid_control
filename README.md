# humanoid_control

A ROS-free, research-oriented humanoid control framework: centroidal nonlinear MPC plus a torque-level whole-body controller. It uses Pinocchio, HPIPM/BLASFEO, MuJoCo, C++17 and optional CUDA. The initial target is the **Unitree G1 EDU 23-DoF**; deployment will be on the robot's onboard Jetson.

**Status:** the robot-independent solvers, the G1 model, contact cone and kinematic-centroidal MPC problem exist and are tested. The MPC solver was selected on the G1 problem (D-021): O1, equality projection + HPIPM, full-step RTI-1. Next are model validation against MuJoCo, the MuJoCo runtime and the whole-body controller. See `PLAN.md` for the plan and `docs/PROGRESS.md` for status.

## Layout
One CMake project. Modules use the `humanoid_` prefix (naming after legged_control), each with `include/<module>/`, `src/` and one library target of the same name:
- `humanoid_optimization`: robot-independent solvers (`ocp/`, `qp/`);
- `humanoid_model`;
- `humanoid_contact`;
- `humanoid_interface`: OCP formulations;
- `humanoid_examples/humanoid_g1/`: robot description.

`tests/` and `bench/` are at the top level. Details are in `docs/ARCHITECTURE.md`.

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

## Simulation
```bash
uv run --locked cmake --preset release && uv run --locked cmake --build --preset release
build/release/apps/g1_sim --duration 5 --log /tmp/g1.bin                  # headless G1 in MuJoCo (PD stance fixture)
build/release/apps/g1_sim --duration 3 --push 1.0 0.1 80 0 0               # 80 N push on the pelvis at t = 1 s for 0.1 s
uv sync --locked --group viz                                               # optional: replay/visualization tools
uv run --locked --group viz python tools/replay.py /tmp/g1.bin --video /tmp/g1.mp4
```
WBC demonstrations (ground-truth state; MuJoCo plant):
```bash
build/release/apps/g1_sim --controller wbc --demo squat --duration 10 --log /tmp/squat.bin --csv /tmp/squat.csv
#   demos: stand | squat | shift_x | shift_y | arms | single_leg | step        (--push T0 DUR FX FY FZ for pushes)
#   --wbc-config humanoid_examples/humanoid_g1/config/wbc_weighted.conf   (weighted WBC: the operational baseline)
#   --set wbc.contact_kp=100                                              (override any WBC config key)
scripts/wbc_push_matrix.sh                                                # push-recovery matrix, both modes
```
Configuration: `humanoid_examples/humanoid_g1/config/*.conf` (INI-style; `--config FILE`, `--wbc-config FILE`).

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
- `humanoid_examples/humanoid_g1/description/`: Unitree G1 model files, BSD-3-Clause (see `LICENSE.unitree` and `SOURCE.md` there).
- All other dependencies are fetched at build time and not redistributed here. Their licenses are listed in `docs/DECISIONS.md`.
