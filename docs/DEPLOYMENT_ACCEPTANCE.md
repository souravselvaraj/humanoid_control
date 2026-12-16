# Acceptance criteria for a laptop deployment (software, against the simulated robot)

Written before the runs they judge; applied by `scripts/hw_sim_matrix.py`. They concern the software over loopback DDS. **Passing them says nothing about the safety of the physical robot**: its firmware, motors, sensors and contact with the ground are not in the test.

Object: `deployment/laptop_v1`, unchanged (manifest id `d821035130f6ed1dc08b1a57734a5e6b04a69a5f805432324233d60af7b5d8b7`), with the binary of the commit named in the result. Sensor noise and biases in "noise" scenarios: twice the nominal noise plus biases (D-046), seeds 1001 to 1003. Each short and load scenario three times, each extended one once. **Every run has to pass; a repeat does not make up for a failure.**

**R: every scenario.** R1: no command with a bad checksum, a non-finite value or a torque beyond the URDF's limits reaches the robot (checked by the robot's side).

**N: nominal scenarios**
| | criterion | origin |
|---|---|---|
| N1 | the robot is upright to the end | – |
| N2 | it receives no damping | – |
| N3 | **missing commands at most 0.5 %**, counted by the robot (commands received against states sent) | fixed 2026-12-15 before the correction it judges; not changed |
| N4 | no gap between commands longer than 10 ms | the watchdogs' limit |
| N5 | the supervisor does not leave nominal (or briefly degraded) operation | D-035, D-050 |
| N6 | the task is done: at least half of the commanded distance or turn after the first 4 s; stepping in place: at least 4 steps | M10's definition of "walk" |
| N7 | clocks and sequence: controller time advances; it does not drift against host time (< 1 ms from the first to the last tenth); commands numbered without a gap; no state used before it arrived; no tick right behind another one without a new state; the controller's count of ticks agrees with the robot's count of commands | new |
| N8 | MPC request to publication, P99 at most 16 ms | PLAN M7: 0.8 of the period |

Reported, not judged: MPC requests over 20 ms, late, expired and rejected plans, WBC failures, safety transitions, all latencies.

**D: faults beyond the bridged bounds**
| | criterion |
|---|---|
| D1 | the robot receives damping (for "every 3rd state missing": the supervisor leaves nominal operation) within: 16 ms for a lost, frozen, corrupt or late stream and for a bad command; 30 ms for a control thread that stops, 45 ms for one that stalls for 30 ms (the limits used since the first matrix); 50 ms for an interrupt, SIGTERM or the regular end; 0.5 s for every 3rd state missing; 1 s for a second controller |
| D2 | nothing but damping afterwards: no automatic return |
| D3 | the second controller ends with exit code 1 |

Falling after damping is not a failure of these criteria and not a success either: **damping is not a recovery strategy for a free-standing robot** (D-052, D-068). It is the intended reaction for commissioning on a support.

**Refusals:** wrong robot revision, wrong ankle mode: never an active command, exit code 1.

**Documented, not judged:** `killed` (SIGKILL). No software can end with damping then; what the robot does is the firmware's and unknown.
