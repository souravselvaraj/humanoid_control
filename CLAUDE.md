# CLAUDE.md — project rules for humanoid_control

`PLAN.md` is the source of truth: architecture, milestones, acceptance criteria, approvals. Read it before starting milestone work. Decisions with evidence are in `docs/DECISIONS.md`.

## Build and test
```bash
uv sync --locked
uv run --locked cmake --preset dev && uv run --locked cmake --build --preset dev && uv run --locked ctest --preset dev
scripts/fetch_cuda_redist.sh   # laptop only, user space; then use the release-cuda preset
```
- Run CMake, Ninja and CTest through `uv run --locked`, so the pinned versions are used. A system CMake is 3.22, which is too old.
- Benchmarks use the `release` or `release-cuda` preset. Benchmark output goes to `bench_results/` (gitignored). Summaries go to `docs/BENCHMARKS.md`, with hardware state recorded.

## Non-negotiable technical rules
- **Language and dependencies**
  - C++17 only, CUDA included (D-003).
  - No ROS/ROS2, no OCS2, no mandatory Python at runtime.
  - Adding a dependency needs a written justification in DECISIONS.md and a pin: uv.lock, or a FetchContent SHA / URL+SHA-256.
- **Compiler flags**
  - **No `-march=native`** or other ISA flags while the prebuilt libpinocchio is used (D-007).
  - `EIGEN_DONT_PARALLELIZE` stays defined globally (D-008). No OpenMP in our code.
  - No fast-math (C++ or CUDA) unless its numerical effect has been measured and recorded.
- **Robot dynamics**
  - Pinocchio is the authoritative dynamics model. MuJoCo is only the simulated plant: control libraries never link MuJoCo.
  - Each thread owns its `pinocchio::Data`.
- **Numerics**
  - No explicit matrix inverses in numerical code; use factorizations or solves, and monitor conditioning.
  - Manifold-aware integrate/difference/interpolate for the floating base. Never interpolate quaternions as Euclidean vectors.
- **Constraints**
  - Constraints are never silently dropped or turned into penalties. Any relaxation is documented per PLAN.md §6.4: what, why, slack definition, penalty, maximum violation, rejection rule.
  - Every constraint term must have a solver consumer.
- **Real-time code**
  - No allocation, blocking, logging I/O or CUDA calls in the real-time WBC thread.
  - Handoffs use triple buffers or bounded SPSC queues. No seqlock over non-atomic Eigen data.

## Conventions (details in docs/MATHEMATICS.md §1)
- **Spatial vectors** are [linear; angular] and wrenches are [f; τ]. World frame is z-up.
- **Quaternion order:**
  - Pinocchio q stores (x, y, z, w);
  - MuJoCo qpos and the Unitree IMU use (w, x, y, z).
  - Convert only at I/O boundaries, with tested converters.
- **Base velocity:** Pinocchio's is LOCAL [v; ω]; MuJoCo qvel is [world linear; body angular].
- **Joints:** joint order is the Pinocchio model order, and hardware slots are mapped **by joint name**. G1 23-DoF: nq = 30, nv = 29, 23 actuated.
- **Units:** SI throughout.

## Safety and approvals
- **Never execute anything that can actuate the physical robot.**
  - Never SSH to or run commands on the robot or its Jetson unless the user explicitly asks for that specific action.
  - Benchmark binaries must not link Unitree SDK2.
  - The robot build (preset `robot`, `HC_ROBOT_NETWORK=ON`, D-074, D-075) can command the robot. Never run its
    `g1_stage2a_damping`, `g1_posture`, `g1_dds_control` or `g1_release_mode` with `--hardware`, not even to test a refusal (use `--rehearsal`, or an interface that does not exist); check
    that the robot link is down before running anything from `build/robot`.
- **Ask before:**
  - consequential architecture changes;
  - sudo or privileged system changes, including kernel, scheduler priority, CPU isolation and GPU clocks or persistence;
  - changes to the Jetson vendor image;
  - destructive operations;
  - remote pushes or publishing;
  - any physical actuation.
- **No approval needed for:** ordinary code and file changes, builds, local tests, local commits.

## Workflow per milestone
1. Objective.
2. Derivation in docs/MATHEMATICS.md.
3. Smallest useful implementation.
4. Build.
5. Tests.
6. Inspect numbers.
7. Benchmark.
8. Fix.
9. Update docs (PROGRESS, DECISIONS, BENCHMARKS, ARCHITECTURE).
10. Scoped commit.

- Do not advance with unresolved correctness ([C]) or safety ([S]) failures.
- Never report a result that was not run. State what was not tested.
- Tolerances are scale-aware: |a−b| ≤ atol + rtol·max(|a|,|b|), justified per quantity. Pinocchio–MuJoCo discrepancies must be explained.
- Create directories and abstractions only when needed. An interface needs at least two real implementations.

## Commits
- Small, logically scoped.
- Never commit build outputs, `.venv/`, `.toolchains/`, `bench_results/`, meshes or other downloaded third-party files, or credentials.
- Show the commit message in the session before committing.
- **No `Co-Authored-By: Claude` (or any Claude attribution) trailer in commit messages** — owner's instruction (2026-12-11).
