# Deployment readiness of the laptop controller (2026-12-17)

**Software preparation, judged against a simulated robot on loopback. Nothing has been connected to the physical robot, and nothing here is a statement about its safety.** Criteria: `docs/DEPLOYMENT_ACCEPTANCE.md`, written before the runs. Decisions and causes: D-067, D-068, D-070.

## Readiness matrix (2026-12-17, corrected 23:30)
**Not cleared to command a robot.** Nothing here has commanded the physical robot. "Passed" means against the simulated robot on
loopback, or read-only on the robot. Each row names the program version it was measured with; The current version is `c0b3876` (controller binary `a17b5538…`, `bench_results/d73/final_bin`): suite and fourth acceptance below.

### Passed
| item | evidence |
|---|---|
| the robot is the model's robot: revision 4, PR mode, 23 joints by name and sign, IMU axes, checksums | read-only sessions of 16 and 17 December, 1.4 million messages without a checksum fault |
| the robot's message stream (1 052 messages, 1 000 usable states per second) | control on the laptop's own 2 ms clock; on the recorded stream every one of 570 000 ticks has a fresh state, at most 2.0 ms old (D-071) |
| sensor errors as measured (IMU frame offset, filtered noise, biases, velocity offsets) | **with the fixed binary (`b9095b0`), the D-071 protocol on its seeds: 130 one-minute runs, 0 falls, 0 refusals, 0 early stops, every task done, supervisor nominal** (before the fix: 3 stopped at step 4); the estimator on 21 min of real data rejects nothing |
| walks stopping at the 4th step | cause found (a contact change on a stage midpoint), fixed; 400 seeds: 12 stops before, 0 after; RTI-1 unchanged (D-071) |
| ending: Ctrl-C, SIGINT, SIGTERM, closed terminal, regular end (`b19436b`) | 15 of 15 in a real terminal and in the matrix: damping as the last word within 2.1 ms |
| stage-2a program (damping only, silence on any fault, operator's code, at most 120 s; `1ead8eb`) | 69 of 69 runs of its matrix after the fixes; no forbidden command ever reached the robot (D-073). Its foreign-traffic check was never what stopped it: every abort for another writer came from discovery first |
| controller ownership diagnostic | asks CheckMode only and cannot release; reports writers, traffic, controller, each PASS, FAIL or UNKNOWN |
| test suite (`c0b3876`, the current version) | 282 of 282 tests with assertions; 0 compiler warnings in our code in the incremental build |
| motor limits | the official sources compared; `laptop_v3` only lowers limits and behaves the same (D-072) |
| joint zeros | only the common offset of the two ankle rolls matters (simulated tolerance about 5 mrad); measured on the robot −0.7 to +3.2 mrad (D-073) |

### Open, software
| item | state |
|---|---|
| **fourth acceptance, the current version `c0b3876` (2026-12-18, 00:00 to 01:43)** | **FAIL: `laptop_v2` 127 of 134, `laptop_v3` 126 of 134**; every run has to pass. Failures: `every_3rd_missing` 3 + 3 (obsolete scenario, criterion kept); the 10-minute walk of each **refused at its start by the new memory check** (memory stalls 8.7 % and 2.4 % of the last 10 s; nothing was commanded); `allocation_churn` 1 in v3 (MPC P99 16.0 ms against 16). Passed besides: the corrected `sparse_stream` 6 of 6 (supervisor after 278 to 314 ms), the old robot 7 of 7, the start command in a terminal 15 of 15, every fault reaction in time (a second controller after at most 119 ms). **Repeated afterwards, not counted:** the 10-minute walk of each version passed (500.00 Hz, nothing missing, MPC P99 11.0 and 11.1 ms) |
| third acceptance (`b19436b`) | FAIL: 127 of 134 per version; the failures listed below |
| `every_3rd_missing`, 3 of 3 per version | **FAIL by its unchanged criterion**: with the robot's stream it no longer leaves a third of the ticks without a state; its replacement `sparse_stream` passes 6 of 6 (supervisor after 154 to 158 ms) |
| `cpu_load`, 1 of 3 (`laptop_v2`) | **FAIL**: the known rare laptop hiccup, 0.62 % missing, one gap of 10.3 ms (D-070 defect 2) |
| `memory_pressure`, 1 of 3 (`laptop_v3`) | **FAIL**: with the laptop swapping (75 000 page faults) the first command took 26 ms to send; the certifier refused, the robot was never released (safe) |
| memory churn (`b19436b`), 20 runs | 5 over the 16 ms MPC limit (every request on the E-cores), **1 fall**: the receive thread 11.4 ms late, the watchdog damped. **Cause open:** 11 180 page faults in the system during that run, but none of its 86 delays over 2 ms coincided with a page fault in the delayed thread; 18 with a preemption |
| MPC on the P-cores (`--mpc-cpus 0-5`, an open experiment) | MPC P99 8.4 to 13.2 ms in 32 runs; **but** under churn 9 of 10 runs failed N7 (0.14 to 0.36 % of commands lost on the way), and starts that followed a restricted run were refused by the CPU check (11 of 11) while none that followed an unrestricted run were: possibly the effect of restriction seen in D-070. Not recommended until an interleaved comparison with pauses, judged on N3, N4, N7 and N8 |
| MPC P99 in the acceptance | at most 18.9 ms (`cpu_load`, the failing run), 18.5 ms in the churn run that fell |
| sanitizers on the new code (2026-12-17, `8ebb024`) | **partly.** UBSan: stage 2a, ownership, pacer, wire format, deployments: 0 findings. TSan: triple buffer, ownership 0 reports; DDS test 5, all inside the SDK (as before). **Not built:** supervisor, estimator, MPC and WBC under any sanitizer, and every test under ASan: the heavy model files do not compile in the 3 to 4 GB the laptop leaves (the build stops itself below 900 MB) |
| memory-pressure start check (`1ead8eb`) | added, **unverified**: nothing shows it would have refused either failing run (pressure read 0.00 at rest with 10 GB in swap); its 2 % bound is not calibrated |
| `sparse_stream`, the replacement of `every_3rd_missing` | passed 6 of 6 with 5 ms of silence, which left 66 % of the ticks without a state, not a third; rerun with 4 ms (34 %) pending |
| stage-2a criterion W4 | no allowance for delivery time: one run 92 us over 6.000 s |
| programs for stages 2b to 5, the robot-network build of stage 2a | not written (proposal for the latter: `docs/ROBOT_BUILD.md`) |

**Operating condition:** no large programs beside the controller. Two runs failed while the laptop swapped heavily; the cause of the fall among them is not established.

### Decisions for the owner
1. `laptop_v3` (recommended: `laptop_v2` asks for more ankle torque than Unitree's limit) or `laptop_v2`.
2. (none on the MPC cores yet: an open experiment, see above.)
3. Building the robot-network version of the stage-2a program (`docs/ROBOT_BUILD.md`).

### Needs the manufacturer
`docs/UNITREE_QUESTIONS.md`, above all: what the motors do when commands stop; how the built-in controller is released and restored.

### Needs a physical authorization, in this order
1. Read-only, the robot standing under its own controller (`scripts/standing_session.sh`): IMU frame, the ankle rolls' zero directly, real ground contact for the estimator, Unitree's own commands recorded.
2. The mode query on the robot (a transmission).
3. The release of the robot's own controller by its operator, robot fully supported.
4. Stage 2a, damping only (after the robot-network build has been reviewed); lab: support, emergency stop, three people.
5. The command-loss test (reviewed separately), then stages 2b to 5.

## Second acceptance: a robot that sends like the physical one (2026-12-16 night; D-071)
Criteria: `docs/DEPLOYMENT_ACCEPTANCE.md`, second part, written before the runs. Programs of commit `26c7f2f` frozen in `bench_results/d71/accept_bin` (SHA256SUMS there; `g1_dds_control` `f545cb61…`). Simulated robot `--robot-stream`; sensor errors `hardware`; started with `scripts/start_controller.sh`; laptop otherwise idle.

| | `laptop_v2` | `laptop_v3` |
|---|---|---|
| runs, passed, failed (killed: documented) | 131: 124, **4**, 3 | 131: 125, **3**, 3 |
| nominal operation (56 runs each): control rate at the robot | 499.88 to 500.18 Hz | 499.69 to 500.14 Hz |
| missing commands, at most (limit 0.5 %) | 0.05 % | 0.08 % |
| longest gap between commands (limit 10 ms) | 7.4 ms | 7.6 ms |
| state sent to its command received, P99, worst run | 3.0 ms | 2.9 ms |
| 10 min walking / standing: MPC P99 | 11.1 / 9.0 ms | 11.1 / 8.4 ms |
| lost, frozen, corrupt, late stream; stopped controller; bad commands; motor fault: damping after at most | 11.8 ms | 10.3 ms |
| Ctrl-C, SIGINT, SIGTERM, closed terminal, regular end (in the matrix and 15 runs in a real terminal) | 0.4 to 2.1 ms | – |
| second controller on the topic | 115 ms (limit 1 s) | 120 ms |
| refusals: wrong revision, ankle mode, posture, motor fault, busy laptop, 333 states per s | all | all |
| half of the CPUs busy (`cpu_load`) | 3 of 3 pass | 3 of 3 pass |
| overload from the 10th second (`overload_during_the_run`) | safe, and nominal to the end in 3 of 3 | safe; damping in 1 of 3 |
| the earlier robot (one state per 2 ms, controller following the arrivals), 7 nominal scenarios | 7 pass | – |
| the earlier sensor errors on the new stream, walking | 3 pass | – |

**Failures, none of them a fall in normal operation:**
1. **`every_3rd_missing`, 3 of 3 for both (D1: the supervisor does not act within 0.5 s).** Every third 2 ms slot of the robot's messages is left out. With the physical robot's stream that still leaves 700 states per second; the controller finds a fresh state in 95 to 99.6 % of its ticks, the newest state is at most 4.5 ms old, and the supervisor rightly stays in normal operation. The scenario no longer makes the condition its criterion was written for (a third of the control ticks without a state). **Not redefined after the fact;** a definition by ticks without a state is proposed to the owner.
2. **`allocation_churn` with `laptop_v2`, 1 of 3 (N8: MPC P99 16.05 ms, limit 16.0).** Six processes allocating and freeing 400 MB in a loop beside the controller. The other five runs: 15.4 to 16.0 ms; in the first acceptance 15.5 ms. Little margin under this load, none without it being needed (normal operation 9 to 11 ms).
3. **Lockstep statistics (D-071): early stops at the 4th step,** 2 to 3 % of walking runs, all profiles, also before. Under test (second block of 300 seeds).

Also from D-071: **joint zeros of 10 mrad make 4 of 20 simulated walks fall.** Measured by hand on 2026-12-17 (`docs/HARDWARE_FINDINGS.md`): knees within 1 to 2 mrad, the common offset of the ankle rolls 1 to 2 mrad; ankle pitch, hips and the difference between the ankle rolls unchecked.

## First acceptance (2026-12-16, D-070): one state per 2 ms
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
9. **Launch gate:** built on 2026-12-18 in the robot build only (D-074, `docs/ROBOT_BUILD.md`), for the owner's review; default
   builds stay loopback-only.

## Only the physical robot can answer
**Stage 1, read-only, was done on 2026-12-16 (`docs/HARDWARE_FINDINGS.md`).**

| question | stage |
|---|---|
| revision (`mode_machine`), ankle mode | **PASS**: 4, PR. The version field reads 0.0; the firmware version is still to be read from Unitree's app |
| message layout and checksum against the real firmware | **PASS**: no checksum fault in 1.4 million messages |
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
