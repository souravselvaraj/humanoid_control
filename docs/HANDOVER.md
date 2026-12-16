# Handover — autonomous development session (2026-12-13)

This document records the state at the end of the session. **Every result is from simulation (MuJoCo 3.17.0) on the development laptop.**
- **The physical robot and its Jetson were never contacted or actuated.**
- **The Jetson is unmeasured;** every latency below is preliminary.

Details live in `docs/PROGRESS.md`, `docs/DECISIONS.md` (D-021 … D-046), `docs/BENCHMARKS.md` and `docs/benchmark_logs/`.

**Update after the review of 94a2b95** (D-039 … D-046; PROGRESS "Review of 94a2b95"). An independent review raised ten findings. All ten were reproduced or verified, then fixed or answered. Sections 2, 3 and 5 below reflect the state after them.
- **Correctness:**
  - the hierarchical-WBC regularization bias is quantified and the exactness claim corrected;
  - a NaN WBC output was certified before; that is fixed.
- **Safety:**
  - observation and state checkpoints come before the estimator and the controllers;
  - the estimator got its own checks;
  - an MPC gate with physical defect thresholds;
  - bounded recovery from missing policies and lost contacts.
- **Runtime:**
  - the warm start is shifted by elapsed time;
  - the complete operational tick makes 0 allocations, including contact transitions.
- **Recovery stepping** exists, but **M7 ≥ 1.5× is still not met.**
- **Robustness:** 10 axes × 50 seeds. PLAN M10's axes pass. An added sensor-bias axis fails (section 3a).

**Update of 2026-12-14 (owner request: RTI-2 / adaptive RTI at 50 Hz; D-053 to D-056).**
- **CPU optimization, numerically neutral.** Full-step RTI without redundant work, a persistent stage-parallel worker pool, allocation-free MPC requests. The closed loop is bitwise identical to `c5ec2b6` for RTI-1, RTI-2 and adaptive RTI, serial or on 3/4 threads.
- **RTI-2 fits the 20 ms period on this laptop.** Realtime with the WBC running, 3 threads, pinned P-cores: request → publication P99 13.2 ms (baseline 17.6 ms), max 15.5 ms, 0 of 14 745 requests over 20 ms; control tick P99 ≤ 0.70 ms.
- **RTI-2 removes the stops.** Held-out, independent and untouched seed sets: 100/0/0 each, 0 rejected plans; RTI-1 95/5/0, 99/1/0, 100/0/0. Ten axes: 200/200 for every arm.
- **Adaptive RTI** now counts its deadline from the request, keeps a certified plan if an extra iteration fails, and walks the five stopped seeds without a rejected plan.
- **Late policies are explicit:** on time, late (activated on receipt while the policy can still be sampled, ≤ 80 ms late by default), expired (never activated), rejected. A first 10 ms bound was measured to turn a slow worker's safe stop into a fallback or a fall and was revised (D-053 addendum).
- **RTI-1 stays the shipped default; RTI-2 is a validated profile** (D-053 final decision). RTI-2 removes the stops and rejected plans on the sensor-axis seed sets and has the same outcomes under packet faults and pushes (foot lifts while walking: 15 falls of 48 against 17, mixed by onset), but serial it has only ~1 ms of margin to the 16 ms P99 target (and misses it with the MPC worker on an E-core). The pinned 3-thread profile gives P99 11.7–13.2 ms and no late policy:
  `g1_mpc_sim ... --realtime --cpu-rt 3 --cpu-mpc 4 --set mpc.threads=3 --set mpc.thread_cpus=5,2` (P-cores 0–5 on the Core Ultra 7 255H). Realtime with a pool refuses to start without helper CPUs (unpinned helpers disturb the control thread). An earlier "unpinned falls" result was an artifact of the harness's own affinity and is withdrawn.
- **Hierarchical WBC jitter** (item 10): investigated, options added (off), no fix; not taken under the MPC (D-054).
- **EKF observability** computed (D-055). **Faster walking** (D-056): 0.4 m/s on ground truth with RTI-2; on the EKF it falls, located in the WBC's use of the estimated orientation; open.
- **Not done:** HPIPM warm starting or state reuse (HPIPM is now about 70 % of an RTI-2 request); the Jetson; any hardware step.

**Update of 2026-12-16 (laptop deployment; D-066 to D-070).** Start with `docs/DEPLOYMENT_READINESS.md`.
- **The controller runs over Unitree's DDS topics against a simulated robot,** 500 Hz counted by the robot, missing commands at most 0.001 % over 10 min, damping within 11 ms of every injected fault. Loopback only; **nothing has been connected to the robot.**
- **Frozen configurations:** `deployment/laptop_v1` (its certifier stops normal walking in 7 of 40 simulated minutes) and `laptop_v2` (one number changed; 1 stop in 200 minutes of all tasks). The owner decides.
- **Operating condition:** a laptop without other heavy programs. Stalls come from competition for the CPU, not from memory, swap or heat.
- **Next step:** the read-only session with the robot (`docs/HARDWARE_READONLY.md`), run by the owner. It sends no command.
- **Profile C** (`config/profile_c.conf`): the owner's choice for 0.2 to 0.4 m/s; not part of the deployment. It falls more often after a sensor outage (D-068).
- **Research closed or parked:** integration (Euler stays, D-066), QP warm start (D-059), planner–WBC consistency (branch, rejected, D-069). Seed sets of D-061 and D-062 are not done.

```bash
# the controller against the simulated robot, two terminals (or scripts/hw_sim_matrix.py)
build/release-sdk2/apps/g1_dds_plant --duration 60 --log /tmp/run
taskset -c 0-13 build/release-sdk2/apps/g1_dds_control --deployment humanoid_examples/humanoid_g1/deployment/laptop_v2 --vx 0.1 --duration 65 --log /tmp/run
python3 scripts/hw_timing_report.py /tmp/run
```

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
- **Lateral 0.05 m/s:** 0.848 m.
- **Backward −0.05 m/s:** −0.884 m.
- **Dynamic step in place:** 17 steps.
- **In every run:** 0 WBC failures, 0 non-foot contacts, CoM error ≤ 2.9 mm, pelvis error ≤ 0.033 rad.

**Timing**
- **MPC, default (O1 RTI-1, N = 25, dt = 0.02 s):** request → publication P50 ≈ 5.5–7, P99 ≈ 8–11 ms (D-053 protocol, realtime with the WBC). **RTI-2 profile** (`--set mpc.iterations=2`): serial P99 14.8–15.3 ms unpinned (worker on a P-core), 19.5 ms with the worker on an E-core; pinned on 3 threads 11.7–13.2 ms.
- **WBC (weighted, HPIPM ROBUST):** P99 0.25–0.38 ms (lockstep walk matrix). The same matrix at 94a2b95 gave 0.23–0.39 ms; the 0.16–0.29 ms quoted here before came from an older measurement. In realtime with the MPC worker running concurrently: P99 0.67–1.0 ms.
- **Realtime loop:** tick-work P99 ≤ 1.26 ms; 0–1 overruns per 30 s.

**Estimation** (contact-aided KF, white sensor noise): drift ≤ 7.4 mm; velocity error after 1 s ≤ 0.042 m/s. **With constant IMU biases, walking fails in 20 % of 30 s runs (section 3a).**

**Constraint satisfaction**
- **WBC:** every published command is independently verified, with dynamics, contact, cone and torque residuals ≤ 1e-6 relative; otherwise it counts as a failure.
- **MPC:** every published plan passes the physical-unit gate (cone, friction, stance residual, joint and velocity limits, lift-off force ceiling).
- **Rejected plans** (0–9 per 950) are never applied. A missing policy triggers bounded recovery (D-041).
- **Supervisor:** clamps total torque; never needed in these runs.

**Tests**
- 177 tests (dev preset), all passing.
- 5 in the `tsan` preset: 3 pass, 2 timing-dependent tests skipped there.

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
**Videos** (local only, never committed; the owner asked for no GitHub release yet, 2026-12-13). Two copies:
- working copy: `/home/sourav/humanoid_control/bench_results/videos/` (gitignored, so `git clean -x` would delete it);
- preserved copy: `/home/sourav/humanoid_control_media/videos_2026-12-13/`, with `SHA256SUMS` (33 files; checked identical to the working copy).

The 16 demonstration videos sent to the owner, under either directory:
- MPC + WBC (final configuration): `g1_mpc_stand.mp4`, `g1_mpc_step_in_place.mp4`, `g1_mpc_walk_forward_0.1.mp4`, `g1_mpc_walk_backward.mp4`, `g1_mpc_walk_lateral.mp4`, `g1_mpc_turn.mp4`, `g1_mpc_walk_arc.mp4`, `g1_mpc_walk_stop.mp4`, `g1_mpc_walk_forward_kf_realtime.mp4`, `g1_mpc_push_backward_10Ns.mp4`. Each has a `.txt` with its command and end-of-run summary.
- WBC demos: `g1_wbc_weighted_{squat,single_leg,shift_y,push_lateral_20Ns}.mp4` and `g1_wbc_hier_{squat,single_leg}.mp4`.

The other `g1_wbc_{weighted,hier}_*.mp4` files and `old/` are earlier renders of the same demos. The WBC demos predate the supervisor and the allocation refactor; both left the WBC demo numbers identical.

### D-053 measurements (exact commands; laptop; see BENCHMARKS for the machine state)
```bash
scripts/snapshot_env.sh > env.txt                                     # software and machine state (read-only)
# One run with per-request timing (realtime, RTI-2 on 3 threads, pinned P-cores):
build/release/apps/g1_mpc_sim --gait walk --vx 0.1 --duration 60 --estimator ekf --realtime --cpu-rt 3 --cpu-mpc 4 \
  --set mpc.iterations=2 --set mpc.threads=3 --set mpc.thread_cpus=5,2 --mpc-timing-csv timing.csv
scripts/mpc_timing_report.py timing.csv --phases --by-tag
# Controlled, interleaved latency protocol (one process at a time; thermal records):
taskset -c 10 python3 scripts/mpc_latency_protocol.py OUT --realtime --variant "r2=--set mpc.iterations=2 --set mpc.threads=3 --set mpc.thread_cpus=5,2" \
  --seeds 133,163,184,195,196 --duration 60 --cpu-rt 3 --cpu-mpc 4
scripts/mpc_latency_summary.py OUT
# Robustness sweep (lockstep; timings from parallel sweeps are not latency evidence):
scripts/robustness_seeds.py OUT --axes sensor --estimator ekf --seeds 100 --seed-offset 300 --duration 60 --extra "--set mpc.iterations=2"
# Isolated stage evaluation and EKF observability:
build/release/bench/bench_stage_parallel 2000 3,4,5,2 1
build/release/apps/g1_mpc_sim --gait walk --vx 0.1 --duration 20 --estimator ekf --ekf-observability 1.0
```

## 2. Milestones
| milestone | state | notes |
|---|---|---|
| M2 model agreement, M3 runtime | done | (before this session's summary) |
| M4 hierarchical / weighted WBC | done | Weighted is the operational baseline. Hierarchical stepping has pelvis excursions (D-031), and a joint slightly passes its URDF limit (D-035). |
| M5 estimation | done: bias-aware EKF (D-048); the KF is the baseline | No force sensors. IMU frame and offset verified only indirectly (D-034). EKF observability stated (MATHEMATICS §15). |
| M6 per-stage footholds and swing in the OCP; planner | done | |
| M7 MPC + WBC | done except the push criterion | Bisected standing thresholds, WBC-only / MPC / MPC + recovery step: backward 10.3 / 10.0 / 11.9 N·s, forward 14.1 / 13.1 / 13.1, lateral 23.1 / 22.7 / 22.5. Not ≥ 1.5× (D-037, D-044). |
| M8 asynchronous execution | done in simulation | Realtime scheduler, TSan, elapsed-time warm start (D-042). **0 allocations in the complete operational tick**, including contact transitions, handoffs, failures and safety transitions (D-045). Jetson unmeasured. |
| M9 walking | done at low speed | The stride limit (0.15 m per 1.1 s cycle) caps it at about 0.136 m/s. PLAN's provisional 0.4 m/s is not reached. |
| M10 GPU | not started | Deferred by the brief. |
| M11 robustness | multi-seed (D-046, D-048) | 10 axes × 50 seeds; the sensor-bias axis passes on the EKF (0 falls in 150 runs; 5 held-out stops); section 3a. |
| Safety supervisor | done for simulation | No fallback is validated on hardware. Joint hold saves standing, not walking. |

## 3. Unmet acceptance criteria and known failures (stated, not hidden)
- **M7 push recovery ≥ 1.5× WBC-only: not met** (D-044). A DCM recovery step adds 19 % backward and nothing forward or laterally. The reasons:
  - lateral pushes load the push-side foot, and crossover steps are not implemented;
  - forward pushes trigger only when the CoM is already at the toes;
  - the MPC rarely gives a valid plan for the imposed schedule change.
- **The MPC without stepping is 1–7 % below WBC-only** in standing push thresholds (D-037).
- **M9 speed:** about 0.14 m/s maximum with the shipped stride limit and timing. **With profile C and RTI-2: 0.2, 0.3 and 0.4 m/s on the EKF with noisy, biased sensors, 300 of 300 untouched runs (D-060);** the shipped references walk 55 of them. ~~On the EKF 0.4 m/s falls; located in the WBC's use of the estimated orientation~~ (D-056, superseded by D-058 and D-060: a wrong contact-wrench reference in the MPC and an EKF that trusted the compliant sole). 0.5 m/s is not reached: 22 to 34 % of the runs walk, whatever the integrator (D-066).
- **Profile C falls more often after a sensor outage** than the shipped references: 38 regressions against 13 improvements in 440 pairs, +5.7 points, 95 % interval +3.6 to +7.7 (D-068), mostly when the sensors fail just after a touchdown.
- **Its acceptance rule failed** (D-060: one stop more than the shipped references, more falls after outages); it is the owner's preferred profile for speed, not the default.
- **Hierarchical WBC:**
  - stepping: 0.22 rad pelvis excursions and 1846 near-limit ticks;
  - falls after a 10 N·s backward push.
  - It is not run under the MPC at all.
- **Policy delay:** 0–2 ms (standing) and 0–6 ms (walking) diverge. The mechanism is known (D-036). The realtime scheduler activates at t0 + 20 ms, so this does not apply in operation, but **a Jetson solve time above about 20 ms would need a longer delay** (30 and 40 ms were stable).
- **Late-touchdown timeout:** now exercised (a 400 ms detection delay; D-043).
- **Never exercised closed loop:** the contact-consistency demotion retry (MATHEMATICS §11); per-level QP timing; the one-tick plant test.
- **Hierarchical-WBC refinement** (exact lexicographic optimum, D-039): available but off. It raises torque jitter 8–30 %, and refined to convergence the hierarchical stepping demo fell.
- **Hierarchical-WBC torque jitter (D-054; explained and reduced by D-061, seed validation under the MPC pending):** stepping per-tick P99 10.4 kN·m/s against 0.2 weighted. Centred regularization, torque and wrench continuity options are implemented (off) and none fixes it; the observed mechanism (contact-bound switching across levels) is a hypothesis; a hierarchy redesign is the owner's call.
- **Owner decisions (2026-12-13), state:**
  - a single invalid packet no longer latches Damping (D-050, simulation; bridging is off by default in `SafetySettings`, on in `mpc.conf`);
  - a joint pushed beyond its limit no longer damps while its recovery is certified, progressing and within 0.5 s (D-051, simulation; off by default in `SafetySettings`). The remaining walking foot-lift falls are the controller's own (no supervisor: same onsets).
- **Held-out sensor-axis stops (D-048, D-052, D-053):** RTI-1 stops in 5 of 100 held-out runs (and 1 of 100 independent ones). **RTI-2 removes every stop (100 / 0 / 0 on the held-out, independent and untouched sets) and now meets the 20 ms deadline on this laptop** (realtime, 3 threads, pinned: P99 13.2 ms, 0 of 14 745 over 20 ms). Adaptive RTI's outcome still depends on machine timing (alone with 3 threads it walks the five seeds; under parallel load it reproduces RTI-1). The Jetson is unmeasured.
- **Prolonged sensing loss while walking is not solved (D-050, D-052):** single support damps and falls; a joint hold started in an unload window can collapse seconds later, and neither a load-share nor a DCM criterion predicts it.
- **Simulation idealizations:**
  - IMU biases are constant if enabled (D-046) and off by default; there is no bias drift;
  - flat ground;
  - plant friction 1.0 by default (0.4 tested once);
  - no actuator dynamics beyond the motor law and armature.

## 3a. Robustness (D-046, D-048; `benchmark_logs/r9_robustness.txt`, `r11_imu_bias.txt`)
Walk at 0.1 m/s, lockstep, supervisor on, 50 seeds per axis.
- **Pass, at 12 s and at 30 s on 10 seeds:** mass ±10 % (and per link), torso CoM ±2 cm, μ 0.4–1.0, torque limits −20 %, command delay 2–10 ms plus observation delay 0–4 ms, touchdown detection up to 60 ms late, and 1 % solver failures (MPC and WBC). 50 of 50 each.
- **KF with twice the noise:** 49 / 1 / 0 (walk / stop / fall) at 30 s.
- **Combined:** 50 / 0 / 0.
- **Sensor axis (2× noise plus constant biases; σ: encoders 2 mrad, gyro 5 mrad/s, accelerometer 0.05 m/s², orientation 5 mrad; assumptions, not G1 data):**
  - KF 37 / 5 / 8 at 30 s;
  - **EKF 50 / 0 / 0 at 30 s and 95 / 5 / 0 on 100 held-out seeds at 60 s** (D-048).
  - The D-046 divergence is diagnosed (D-047): the gyro bias enters the KF's foot-at-rest velocity row, and the estimate frame drifts. Standing references were fixed in that frame (fixed by D-049); walking offsets were amplified 3–5×. It is not the MPC.
  - **Before hardware walking:** the IMU's real bias specification; whether the vendor quaternion is consistent with the raw gyro; the sole's flatness and compliance (the EKF's tilt reference).
- **Re-checked with the final code:** the D-043 and D-044 results, the walk matrix, and the regenerated "Final state" logs.
- **Correction to D-043:** a 180 N foot lift while walking survives at t = 4 s. At t = 5 s, another gait phase, it falls through the supervisor's joint-limit Damping (it survives without the supervisor). This is the same owner decision as in section 3.

## 4. Blockers needing the owner
- **Jetson:** facts (JetPack/CUDA/gcc/cores) and timing. Needs authorization to inspect.
- **Robot revision:** confirm via `mode_machine`, read-only: `docs/HARDWARE_READONLY.md` (M12; needs authorization, run by the owner).
- **Privileged settings:** RT priority, affinity and CPU isolation for realtime runs on the laptop or Jetson. Needs approval.
- **Hardware-justified limits:** the torque-rate limit (currently 2× the simulated maximum), and the ankle PR-mode limits.

## 5. Next milestones (recommended order)
**Open items first:**
- **Owner decisions needed:** adopting RTI-2 (validated for robustness; deadline met with margin only in the pinned 3-thread profile, D-053), and the Jetson's configuration once measured; the hierarchy redesign for WBC continuity (D-054).
- ~~the RTI-2 / deadline trade-off (D-052)~~: resolved by D-053 on the laptop; the Jetson is unmeasured.
- **Stated as not solved:** prolonged sensing loss while walking (D-052).
- *Closed:* the IMU-bias divergence (D-047–D-049), the single-packet Damping latch (D-050), and the supervisor-induced joint-limit falls (D-051).

1. **Jetson measurement**, with the owner's authorization, and the policy delay T chosen from it.
2. **Push recovery beyond the ankle strategy:**
   - crossover or inner-foot steps;
   - stepping that starts during the push (a momentum/external-force observer, not force sensors);
   - footholds and timing as MPC decision variables (D-044).
3. **Faster walking:** shorter cycle and stride limit, with a longer horizon only if the timing allows.
4. **Robustness:** extend the axes where D-046 shows a stop or fall rate; terrain (non-flat ground breaks the KF height update and the contact-loss criterion).
5. **Hierarchical WBC:** smoothing for the exact refinement (D-039 addendum); under the MPC, if wanted.

## 6. Commits
- All pushed to `origin/main`; no force-push, no history rewrite.
- The commits of this session run from `a33581f` through the last commit; see `git log`.
- **Every commit message was written inline in the commit command, visible in the session transcript.** None was shown as separate prose before committing.
- `a11797d` (before the session summary) is the one whose message was never shown in any form.
