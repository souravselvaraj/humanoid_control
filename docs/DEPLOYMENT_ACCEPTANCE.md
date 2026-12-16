# Acceptance criteria for a laptop deployment (software, against the simulated robot)

Written before the runs they judge; applied by `scripts/hw_sim_matrix.py`. They concern the software over loopback DDS. **Passing them says nothing about the safety of the physical robot**: its firmware, motors, sensors and contact with the ground are not in the test.

Object: `deployment/laptop_v1`, unchanged (manifest id `d821035130f6ed1dc08b1a57734a5e6b04a69a5f805432324233d60af7b5d8b7`), with the binary of the commit named in the result. Sensor noise and biases in "noise" scenarios: twice the nominal noise plus biases (D-046), seeds 1001 to 1003. Each short and load scenario three times, each extended one once. **Every run has to pass; a repeat does not make up for a failure.**

**R: every scenario.** R1: no command with a bad checksum, a non-finite value or a torque beyond the URDF's limits reaches the robot (checked by the robot's side).

**N: nominal scenarios**
| | criterion | origin |
|---|---|---|
| N1 | the robot is upright to the end | – |
| N2 | it receives no damping | – |
| N3 | **missing commands at most 0.5 %**, counted by the robot (commands received against the robot's 2 ms slots) | limit fixed 2026-12-15 before the correction it judges; not changed. *Amended 2026-12-16, during the runs:* the reference was "states sent", which counts a state sent twice as two and a state left out as none; a slot is stricter where states are missing and correct where they are doubled. It turned 3 false failures per configuration into passes and no failure into anything else |
| N4 | no gap between commands longer than 10 ms | the watchdogs' limit |
| N5 | the supervisor does not leave nominal (or briefly degraded) operation | D-035, D-050 |
| N6 | the task is done: at least half of the commanded distance or turn after the first 4 s; stepping in place: at least 4 steps | M10's definition of "walk" |
| N7 | clocks and sequence: controller time advances; it does not drift against host time (< 1 ms from the first to the last tenth); commands numbered without a gap; no state used before it arrived; no tick right behind another one without a new state; the controller's count of ticks agrees with the robot's count of commands | new |
| N8 | MPC request to publication, P99 at most 16 ms | PLAN M7: 0.8 of the period |

Reported, not judged: MPC requests over 20 ms, late, expired and rejected plans, WBC failures, safety transitions, all latencies.

**D: faults beyond the bridged bounds**
| | criterion |
|---|---|
| D1 | the robot receives damping (for "every 3rd state missing": the supervisor leaves nominal operation) within: 16 ms for a lost, frozen, corrupt or late stream, for a bad command and for a motor fault code; 30 ms for a control thread that stops, 45 ms for one that stalls for 30 ms (the limits used since the first matrix); 50 ms for an interrupt, SIGTERM, a closed terminal or the regular end; 0.5 s for every 3rd state missing; 1 s for a second controller |
| D2 | nothing but damping afterwards: no automatic return |
| D3 | the second controller ends with exit code 1 |

Falling after damping is not a failure of these criteria and not a success either: **damping is not a recovery strategy for a free-standing robot** (D-052, D-068). It is the intended reaction for commissioning on a support.

**Refusals:** wrong robot revision, wrong ankle mode, another posture than standing, a motor fault code at the start: never an active command, exit code 1.

**Beside other work** (after the cause of the stalls was established, D-070; before these runs)
| scenario | load | criterion |
|---|---|---|
| `cpu_load` | 8 busy loops, half of the CPUs | nominal, N1 to N8 |
| `memory_pressure` | memory held until 2 GB are available | nominal, N1 to N8 |
| `allocation_churn` | 6 processes mapping, touching and freeing 400 MB | nominal, N1 to N8 |
| `starts_on_a_busy_laptop` | 16 busy loops, all CPUs, before the start | refused |
| `overload_during_the_run` | 16 busy loops from the 10th second | safe: R1, and D2 if it damps. **Not expected to stay nominal:** the operating condition is a laptop without other heavy programs |

**Documented, not judged:** `killed` (SIGKILL). No software can end with damping then; what the robot does is the firmware's and unknown.
