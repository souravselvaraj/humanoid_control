# Deployment readiness of the laptop controller (2026-12-16)

**Software preparation, judged against a simulated robot on loopback. Nothing has been connected to the physical robot, and nothing here is a statement about its safety.** Criteria: `docs/DEPLOYMENT_ACCEPTANCE.md`, written before the runs. Decisions and causes: D-067, D-068, D-070.

## Verdict
- **The software is ready for the read-only session** (`docs/HARDWARE_READONLY.md`), which sends no command.
- **It is not cleared to command a robot.** That needs the items marked PENDING below, the launch gate, and the owner's authorization for each stage (`docs/HARDWARE_COMMISSIONING.md`).
- **Two command envelopes are on the table; the owner decides.** Both can stop the robot without need: `laptop_v1` in 7 of 40 simulated minutes of walking; `laptop_v2`, which differs in one number, in 1 of 200 minutes of all tasks. On a support an unneeded stop costs a restart. A free-standing robot falls.

## What was judged
| | |
|---|---|
| binaries | commit `06d0309`, `bench_results/d70/bin` (local), SHA-256: g1_dds_control `8b8ad4ab…`, g1_dds_plant `29d392a1…`, g1_hw_observe `6ef9a5d4…` |
| configuration | `deployment/laptop_v1`, id `d821035130f6…`; `deployment/laptop_v2`, id `b9461bdb03f7…` (`certifier.conf: max_torque_step` 1.0 → 1.5, nothing else) |
| controller | RTI-1, serial MPC, weighted WBC, Euler, bias-aware EKF, shipped references; profile C, hybrid integration, hierarchical WBC, warm start and every other option off |
| task | standing, stepping in place, walking ≤ 0.1 m/s, sideways ≤ 0.05 m/s, turning ≤ 0.2 rad/s |
| seeds | sensor noise (twice nominal) and biases: 1001, 1002, 1003 |
| operating condition | laptop without other heavy programs (the controller refuses to start otherwise) |

## Acceptance matrix
PASS: every run met the criteria. FAIL: at least one did not. PENDING: needs the physical robot or a decision.

| item | laptop_v1 | laptop_v2 | evidence |
|---|---|---|---|
| Standing, stepping, walking, sideways, turning, start and stop (7 scenarios × 3) | PASS | PASS | 500.0 Hz counted by the robot, missing commands ≤ 0.03 %, longest gap 7.4 ms (beside a stall of 5 ms made on purpose) |
| The robot's clock 200 ppm off; 10 min at 100 ppm | PASS | PASS | no drift (< 0.02 ms over 10 min) |
| Push of 5 N s while standing | PASS | PASS | |
| Late, missing, corrupt, doubled observations within the bridged bounds (5 × 3); controller stall of 5 ms | PASS | PASS | |
| Lost, frozen, corrupt, 14 ms late stream (4 × 3) | PASS | PASS | damping at the robot after at most 10.9 ms |
| Every 3rd observation missing | PASS | PASS | supervisor acts after 0.30 s |
| Controller stops, or stalls for 30 ms | PASS | PASS | at most 10.6 ms |
| Invalid commands: NaN, torque, gain, position (4 × 3) | PASS | PASS | at most 2.7 ms; none reached the robot |
| Motor fault code | PASS | PASS | at most 2.3 ms |
| Ctrl-C, SIGTERM, closed terminal, regular end | PASS | PASS | damping is the last word |
| Second controller on the topic | PASS | PASS | first one damps after 56 ms, second one refuses |
| Wrong revision, wrong ankle mode, wrong posture, motor fault at the start; busy laptop | PASS | PASS | never a command |
| Memory pressure, allocation churn | PASS | PASS | after repeating runs the test rig had spoiled, see below |
| Overload that begins during the run | PASS (safe) | PASS (safe) | **damping: the robot falls** in 9 of 9 valid runs |
| Half of the CPUs busy | **FAIL** | **FAIL** | 1 of 12 runs of 20 s (N4, N7), see defect 2. The run was one of `laptop_v1`; the binary is the same, so the verdict is too |
| The start command of the checklist (`systemd-inhibit … taskset …`): Ctrl-C, closed window, SIGTERM, regular end, in a real terminal | PASS | PASS | 12 of 12, damping after at most 2.7 ms (`scripts/hw_launch_test.py`) |
| The short and 10 min scenarios once more, started with that command (`laptop_v2`) | – | **FAIL** (1 of 38 judged) | `operator_interrupt`: the test sends SIGINT to the wrapper only, and `systemd-inhibit` ignores it; the controller went on. Ctrl-C in a terminal reaches both and works (row above). All others pass; 10 min standing without one MPC request over 20 ms |
| Standing for 10 min; walking for 10 min | PASS | PASS | missing ≤ 0.001 %, longest gap 4.4 ms |
| **Certifier never stops normal operation** (lockstep, one-minute runs) | **FAIL** (7 of 80) | **FAIL, rare** (1 of 200) | v1: torque change at ankle roll and waist yaw, all while walking (7 of 40). v2, fresh seeds: 0 of 120 walking, 1 of 20 sideways: right knee 78 N m for 18 ms, limit 72, URDF 139 |
| MPC request to publication, P99 ≤ 16 ms | PASS | PASS | 10.5 ms walking, 8.0 ms standing (10 min) |
| Test suite, sanitizers, compiler warnings | PASS | PASS | 265 of 265 tests with assertions, no compiler warnings; ThreadSanitizer: no report on our data; address and undefined-behaviour sanitizers: no report in the hardware interface, supervisor and estimator (8 test programs). Suite and ThreadSanitizer were run from `scripts/checks.sh`; the other two with the same settings before that script was committed (its own run of them was stopped when the laptop ran low on memory). Not covered by the latter two: the MPC, the WBC and the controller program (their build needs more memory than was free) |
| Damping after SIGKILL or a crash | PENDING | PENDING | impossible in software; depends on the firmware |

**A pass in the scenario matrix does not outweigh a failure in the statistics:** the matrix holds 33 minutes of normal operation per configuration, the statistics 80 and 200. Over DDS `laptop_v1` came to 98.9 % of its bound without being stopped. For `laptop_v2`, one stop in 200 minutes means: anything up to about one in 36 minutes is compatible with it (95 %).

**Runs that were repeated, and why.** (a) `every_one_twice` was first judged FAIL because the judge counted a state sent twice as two; the reference is now the robot's 2 ms slot, which is stricter elsewhere; same logs, no new runs. (b) `overload_during_the_run` and `allocation_churn`: 4 runs never started, because the overload of the run before was still in the 10 s average; the whole load group was repeated with a pause of 40 s. In that repetition `cpu_load` failed once for `laptop_v1`. The binary is the same, so the event belongs to the laptop and not to that configuration.

## Open software defects and limits
1. **The certifier's limits come from too little data** (27 runs of 15 s) and stop normal operation: `laptop_v1` often, `laptop_v2` rarely (above). The limits are not the motors' either, so they will have to be set again when Unitree's data are known. For commissioning on a support a tight envelope is the safer error. **The owner decides** between v1, v2 and new limits; nothing was changed after the fact.
2. **A rare hiccup of the whole laptop:** once, with half of the CPUs busy, all processes were late at the same moment. The controller left at most 9.1 ms between two commands and made no catch-up tick; the simulated robot's receiving thread slept for 20 ms and missed four of them, so most of the gap belongs to the test rig, which the real robot does not share. Cause unknown. Not seen again in 30 min beside 2, 4 and 8 busy CPUs, nor in 40 min on an idle laptop. At ordinary priority nothing excludes it.
3. **An overloaded laptop ends in damping.** Established cause: competition for the CPU (D-070). The refusal to start on a busy laptop is a help, not a guarantee: it looks at the share of the last 10 s in which tasks waited for a CPU, and with all 16 CPUs taken that read 2.1 to 6.1 % against the limit of 2 %. A program started later is not seen at all; then only the watchdogs act. Real-time priority would address it; untested, privileged, the owner's decision.
4. **MPC requests over 20 ms while standing** (0.1–0.2 %): the MPC thread lands on one of the two low-power cores. `taskset -c 0-13` before the command removes them (0 of 14 838 requests against 22 of 14 837). Late plans were used on arrival, none was lost. The first acceptance runs were made without it; with it, 10 min of standing had none.
5. **Forward push of 10 N s while standing with sensor noise: falls in about half of the runs** (controller limit, D-067).
6. **Loss of the sensors while walking always ends in a fall** (D-052, D-068).
7. **The SDK's CycloneDDS aborts when a subscription is closed while messages arrive;** worked around by never closing one. ThreadSanitizer reports five races inside the SDK while a reader is set up, none on our data.
8. **`kill -INT` on the wrapper does not stop the controller** (above). From another window: `kill -TERM`.
9. **No launch gate** (`--hardware`, confirmation): not built on purpose; the command channel is loopback-only.

## Only the physical robot can answer
**Stage 1, read-only, was done on 2026-12-16 (`docs/HARDWARE_FINDINGS.md`).**

| question | stage |
|---|---|
| revision (`mode_machine`), ankle mode | **PASS**: 4, PR. The version field reads 0.0; the firmware version is still to be read from Unitree's app |
| message layout and checksum against the real firmware | **PASS**: no checksum fault in 0.9 million messages |
| names and directions of the 23 joints; encoder noise | **PASS**; zero positions checked at stops for knees, wrists, elbows and ankle roll only |
| IMU axes, noise, bias | axes **PASS**; the accelerometer bias is two to three times the simulated one: simulation to be repeated |
| rate, gaps and clock of `rt/lowstate` over the real network | 1 000 ticks per s, longest gap 2.7 ms in 10 min, no drift; **FAIL** of our start condition, which expects a multiple of 500 messages per s (1 052 come) |
| who publishes on `rt/lowcmd`, and how the robot's own controller is released | the robot's own `humanoid`, always; releasing it: PENDING, Unitree's procedure |
| motor torque and speed limits, ankles in PR mode in particular | Unitree's data, then 2 |
| **what the firmware does when commands stop, with a bad checksum, after a killed process** | 2, supported |
| round-trip latency with the real network and firmware | 2 |
| torque accuracy, friction, `tau_est` | 2, 3 |
| emergency stop | 2, before any command |
| sole geometry, compliance, friction | 4 |

**Damping is the intended reaction for a supported robot. It is not a validated recovery strategy for a free-standing one:** in simulation the robot is on the floor about 0.4 s later.

## Reproduce
```bash
uv run --locked cmake --preset release-sdk2 && uv run --locked cmake --build --preset release-sdk2 -j 1
D=humanoid_examples/humanoid_g1/deployment/laptop_v2
python3 scripts/hw_sim_matrix.py OUT --deployment $D --groups short,load,extended --repeat 3     # about 1 h, idle laptop
python3 scripts/certifier_margin.py OUT --deployment $D                                         # lockstep, about 15 min
python3 scripts/hw_stall_study.py OUT --deployment $D --arms idle,cpu8,cpu16,cpu16+pin,cpu16+excl --repeat 4
python3 scripts/hw_timing_report.py OUT/walk_10min_0                                            # latencies of one run
python3 scripts/hw_launch_test.py OUT --deployment $D                                           # the start command in a terminal
scripts/checks.sh suite; scripts/checks.sh tsan; scripts/checks.sh asan; scripts/checks.sh ubsan
scripts/latency_block.sh bench_results/d66_frozen; scripts/warm_start_seeds.sh                  # D-066, D-059 (local frozen binaries)
```

**Which commit.** The judged controller is that of `06d0309a8e78d2d0eca2b6c536e15822723f0e5e`; since then only a comment in it has changed, and the read-only tool (its guided mode crashed on a robot of another revision; found in the final review, fixed). The judge and the scripts above are newer: use the commit that contains this file, not `06d0309`, whose judge counts a state sent twice as two. SHA-256 of the judged binaries:
`g1_dds_control` 8b8ad4ab30eae9f24fe4207ce097d49744078a55d70a7836252f4f51d6913fac
`g1_dds_plant` 29d392a10ef5a70be1ecd1f7d5ec0473821dbfc0938f48a2c56567124287d848
