# Handover — autonomous development session (2026-12-13)

This document records the state at the end of the session. **Every result is from simulation (MuJoCo 3.17.0) on the development laptop.**
- **The physical robot and its Jetson were never contacted or actuated.**
- **The Jetson is unmeasured;** every latency below is preliminary.

Details live in `docs/PROGRESS.md`, `docs/DECISIONS.md` (D-021 … D-038), `docs/BENCHMARKS.md` and `docs/benchmark_logs/`.

## 1. What runs
The G1 EDU 23-DoF (rev_1_0 model) does the following in MuJoCo:

**With the WBC alone** (`g1_sim --controller wbc`, weighted and strict-hierarchical modes):
- stand, squat (8 cm), forward and lateral weight shifts, arm motion;
- single-leg balance, slow stepping in place;
- lateral and forward push recovery.

**With the centroidal MPC + weighted WBC** (`g1_mpc_sim`):
- stand and dynamic stepping in place;
- walking forward, backward and laterally, turning, an arc, and stopping on command;
- standing push recovery;
- on ground truth **and** on the contact-aided KF estimate (with sensor noise);
- in lockstep **and** in realtime (MPC worker thread, 500 Hz wall-clock loop);
- with the safety supervisor in the loop.

**Squatting is a WBC-only demonstration.** The MPC has no CoM-height command yet.

## 1a. Key numbers (current configuration; BENCHMARKS "Final state")
**Walking and stepping** (MPC + weighted WBC, ground truth, lockstep, 20 s)
- **Walk 0.1 m/s:** 1.781 m.
- **Turn 0.2 rad/s:** 3.64 rad.
- **Lateral 0.05 m/s:** 0.849 m.
- **Backward −0.05 m/s:** −0.884 m.
- **Dynamic step in place:** 17 steps.
- **In every run:** 0 WBC failures, 0 non-foot contacts, CoM error ≤ 2.5 mm, pelvis error ≤ 0.033 rad.

**Timing**
- **MPC (O1 RTI-1, N = 25, dt = 0.02 s) on the laptop:** median 6–9 ms, P99 7–12 ms per tick.
- **WBC (weighted, HPIPM ROBUST):** P99 0.16–0.29 ms.
- **Realtime loop:** tick-work P99 ≤ 1.2 ms; 1–12 overruns per 30 s.

**Estimation** (contact-aided KF, sensor noise): drift ≤ 5.6 mm; velocity RMS ≤ 12 mm/s.

**Constraint satisfaction**
- **WBC:** every published command is independently verified, with dynamics, contact, cone and torque residuals ≤ 1e-6 relative; otherwise it counts as a failure.
- **MPC:** every published plan passes the physical-unit gate (cone, friction, stance residual, joint and velocity limits, lift-off force ceiling).
- **Rejected plans** (0–6 per 950) are never applied.
- **Supervisor:** clamps total torque; never needed in these runs.

**Tests**
- 145 tests (dev preset), all passing.
- 4 in the `tsan` preset: 3 pass, 1 timing-dependent test skipped there.

## 1b. Demonstrations (exact commands)
```bash
uv sync --locked && uv sync --locked --group viz
uv run --locked cmake --preset release && uv run --locked cmake --build --preset release
build/release/apps/g1_mpc_sim --gait walk --vx 0.1 --duration 20 --log /tmp/walk.bin     # MPC + WBC walking
build/release/apps/g1_mpc_sim --gait walk --vx 0.1 --wz 0.15 --duration 20 --estimator kf --realtime
build/release/apps/g1_sim --controller wbc --demo squat --wbc-config humanoid_examples/humanoid_g1/config/wbc_weighted.conf --duration 10
uv run --locked --group viz python tools/replay.py /tmp/walk.bin --video /tmp/walk.mp4
scripts/mpc_walk_matrix.sh; scripts/wbc_demo_matrix.sh; scripts/mpc_push_comparison.sh; scripts/robustness_sweep.sh
```
**Videos** (local, not committed: `bench_results/` is gitignored), in `bench_results/videos/`:
- `g1_mpc_*.mp4`: MPC + WBC stand, step, walk forward / backward / lateral, turn, arc, stop, walk on the KF in realtime, backward 10 N·s push. Rendered with the final configuration.
- `g1_wbc_{weighted,hier}_*.mp4`: the WBC demos. They predate the supervisor and the allocation refactor; both left the WBC demo numbers identical.

## 2. Milestones
| milestone | state | notes |
|---|---|---|
| M2 model agreement, M3 runtime | done | (before this session's summary) |
| M4 hierarchical / weighted WBC | done | Weighted is the operational baseline. Hierarchical stepping has pelvis excursions (D-031), and a joint slightly passes its URDF limit (D-035). |
| M5 estimation | done (baseline KF) | No force sensors. IMU frame and offset verified only indirectly (D-034). |
| M6 per-stage footholds and swing in the OCP; planner | done | |
| M7 MPC + WBC | done except the push criterion | Push recovery is equal to WBC-only (same pushes survived), not ≥ 1.5× (D-037). |
| M8 asynchronous execution | **partial** | Realtime scheduler, TSan, 0 allocations on steady and handoff ticks. **Contact-mode changes still allocate** in the RT thread. |
| M9 walking | done at low speed | The stride limit (0.15 m per 1.1 s cycle) caps it at about 0.136 m/s. PLAN's provisional 0.4 m/s is not reached. |
| M10 GPU | not started | Deferred by the brief. |
| M11 robustness | smoke subset only | One seed per cell. PLAN's ≥ 50 seeds per axis not done. |
| Safety supervisor | done for simulation | No fallback is validated on hardware. Joint hold saves standing, not walking. |

## 3. Unmet acceptance criteria and known failures (stated, not hidden)
- **M7 push recovery ≥ 1.5× WBC-only: not met.** MPC + WBC survives the same pushes as WBC-only, with slightly larger peaks.
  - The backward-push regression was found and fixed (angular-momentum cost; D-037 revision).
  - The first diagnosis ("formulation limit") was wrong and is retracted in D-037.
- **M8 "0 RT allocations": partly met.** Contact-mode changes re-size the WBC problem (about 18–37 allocations per change, two changes per step).
- **M9 speed:** about 0.14 m/s maximum with the current stride limit and timing. 0.4 m/s was not attempted.
- **Hierarchical WBC:**
  - stepping: 0.22 rad pelvis excursions and 1846 near-limit ticks;
  - falls after a 10 N·s backward push.
  - It is not run under the MPC at all.
- **Policy delay:** 0–2 ms (standing) and 0–6 ms (walking) diverge. The mechanism is known (D-036). The realtime scheduler activates at t0 + 20 ms, so this does not apply in operation, but **a Jetson solve time above about 20 ms would need a longer delay** (30 and 40 ms were stable).
- **Never exercised closed loop:** the late-touchdown timeout path; the contact-consistency demotion retry (MATHEMATICS §11); per-level QP timing; the one-tick plant test.
- **Simulation idealizations:**
  - the IMU orientation is truth plus white noise (no bias or drift);
  - flat ground;
  - plant friction 1.0 by default (0.4 tested once);
  - no actuator dynamics beyond the motor law and armature.

## 4. Blockers needing the owner
- **Jetson:** facts (JetPack/CUDA/gcc/cores) and timing. Needs authorization to inspect.
- **Robot revision:** confirm via `mode_machine`, read-only.
- **Privileged settings:** RT priority, affinity and CPU isolation for realtime runs on the laptop or Jetson. Needs approval.
- **Hardware-justified limits:** the torque-rate limit (currently 2× the simulated maximum), and the ankle PR-mode limits.

## 5. Next milestones (recommended order)
1. **M8 completion:** per-contact-pattern WBC workspaces, for no allocation on mode changes.
2. **Recovery stepping (capture steps) in the planner.** This is the remaining route to the M7 push criterion.
3. **Jetson measurement**, with the owner's authorization, and the policy delay T chosen from it.
4. **M11:** ≥ 50 seeds per axis, plus mass, CoM and torque-limit perturbations.
5. **Faster walking:** shorter cycle and stride limit, with a longer horizon only if the timing allows.
6. **Hierarchical WBC under the MPC**, if wanted.

## 6. Commits
- All pushed to `origin/main`; no force-push, no history rewrite.
- The commits of this session run from `a33581f` through the last commit; see `git log`.
- **Every commit message was written inline in the commit command, visible in the session transcript.** None was shown as separate prose before committing.
- `a11797d` (before the session summary) is the one whose message was never shown in any form.
