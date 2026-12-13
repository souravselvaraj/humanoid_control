# humanoid_control

A ROS-free, research-oriented humanoid control framework: centroidal nonlinear MPC plus a torque-level whole-body controller. It uses Pinocchio, HPIPM/BLASFEO, MuJoCo, C++17 and optional CUDA. The initial target is the **Unitree G1 EDU 23-DoF**; deployment will be on the robot's onboard Jetson.

**Status (2026-12-13).** In MuJoCo the G1 stands, squats, shifts its weight, balances on one leg, steps in place and walks. Walking covers forward, backward, lateral and turning motion and stopping, using our kinematic-centroidal MPC and our weighted whole-body controller.
- **Estimated state:** the same runs work on our contact-aided Kalman filter (encoders, IMU and kinematics; the G1 has no force sensors), including with sensor noise.
- **Schedulers:** lockstep, and a realtime scheduler with the MPC on its own thread.
- **Safety:** an independent supervisor is in the loop.
- **The physical robot has never been actuated.**

See `docs/PROGRESS.md` for status and open items, and `docs/BENCHMARKS.md` for measured results.

## Layout
One CMake project. Modules use the `humanoid_` prefix (naming after legged_control), each with `include/<module>/`, `src/` and one library target of the same name:

| module | contents |
|---|---|
| `humanoid_common` | types, `RobotIO`, motor law, INI config, lock-free triple buffer |
| `humanoid_optimization` | robot-independent solvers: SQP (O1), OCP-QP (HPIPM) and dense QP backends |
| `humanoid_model` | Pinocchio G1 model, limits, standing posture |
| `humanoid_contact` | wrench cones |
| `humanoid_interface` | the kinematic-centroidal OCP |
| `humanoid_planning` | gait planner: schedule, footholds, swing, LIP CoM reference |
| `humanoid_mpc` | MPC runner, publication gate, time-indexed policy |
| `humanoid_wbc` | weighted and strict-hierarchical whole-body controller |
| `humanoid_estimation` | contact-aided Kalman filter |
| `humanoid_safety` | safety supervisor |
| `humanoid_controllers` | WBC demonstrations, MPC + WBC controller (lockstep and realtime) |
| `humanoid_mujoco` | simulation plant (simulation only) |

- **Robot files:** `humanoid_examples/humanoid_g1/`, with the description and `config/*.conf`.
- **Apps:** `g1_sim` and `g1_mpc_sim` in `apps/`.
- **Tests and benchmarks:** `tests/` and `bench/`, at the top level.

Details are in `docs/ARCHITECTURE.md`.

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
uv sync --locked --group viz                                               # optional: replay/visualization tools
```
**Centroidal MPC + WBC** (`g1_mpc_sim`). The WBC alone stands until t = 1 s; then the MPC takes over.
```bash
build/release/apps/g1_mpc_sim --gait walk --vx 0.1 --duration 20 --log /tmp/walk.bin
uv run --locked --group viz python tools/replay.py /tmp/walk.bin --video /tmp/walk.mp4
#   --gait stand | step | walk     --vx --vy [m/s] --wz [rad/s]     --stop-at T
#   --estimator kf      run on the Kalman-filter estimate (default: ground truth)
#   --realtime          MPC on a worker thread, 500 Hz paced on the wall clock (default: lockstep)
#   --push T0 DUR FX FY FZ   --inject-nan T   --inject-controller-failure T   --no-safety   --csv FILE
#   --random-faults P_MPC P_WBC   --random-touchdown-delay MAX   (robustness; seeded by simulation.seed)
#   --set key=value     any controller or plant key (e.g. --set simulation.friction=0.4 --set mpc.policy_delay=0.03)
scripts/mpc_walk_matrix.sh [--estimator kf]       # stand, step, walk in every direction, turn, stop
scripts/mpc_push_comparison.sh                    # push recovery, MPC + WBC vs WBC-only
scripts/robustness_sweep.sh                       # friction, command delay, sensor noise (one seed per cell)
scripts/robustness_seeds.py bench_results/rob     # multi-seed robustness, 50 seeds per axis (D-046; --duration, --axes)
```
**WBC demonstrations** (`g1_sim`; ground truth unless `--estimator kf`):
```bash
build/release/apps/g1_sim --controller wbc --demo squat --duration 10 --log /tmp/squat.bin --csv /tmp/squat.csv
#   demos: stand | squat | shift_x | shift_y | arms | single_leg | step        (--push T0 DUR FX FY FZ for pushes)
#   --wbc-config humanoid_examples/humanoid_g1/config/wbc_weighted.conf   (weighted WBC: the operational baseline;
#                                                                          default wbc.conf: strict hierarchy)
scripts/wbc_demo_matrix.sh [out_dir [--estimator kf]]    # every demo, both modes
scripts/wbc_push_matrix.sh                                # push-recovery matrix, both modes
```
**Configuration** (`humanoid_examples/humanoid_g1/config/`, INI style):
- `simulation.conf`: plant, standing posture, sensor noise.
- `wbc.conf` / `wbc_weighted.conf`: WBC tasks and solver.
- `mpc.conf`: MPC, gait and policy settings, layered on the WBC configuration.

**ThreadSanitizer** for the threaded code: `uv run --locked cmake --preset tsan && uv run --locked cmake --build --preset tsan && uv run --locked ctest --preset tsan`.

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
