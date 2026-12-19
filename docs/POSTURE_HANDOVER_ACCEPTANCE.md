# Posture stage and supported start: acceptance on loopback (D-075; fixed before the runs, 2026-12-18)

Programs of the robot build (`build/robot`), frozen with their checksums before the runs; the simulated robot (`g1_dds_plant`)
judges, never the program under test. **Loopback says nothing about the real firmware, the real support or the real robot's
friction and delays.** The simulated robot here:
- hangs from a hoist (`simulation.rope`: an assumption, the lab's support is unknown), 0.3 m above the floor, physics from the
  start;
- has passive joint damping 0.5 N m s/rad and Coulomb friction 0.3 N m (assumptions, until stages 2a and 2b; amended before the
  acceptance runs: without friction a hanging leg's hip yaw, which gravity does not hold, drifted 2.3 rad during the joint tests);
- has every command-loss model where named (`--command-loss hold|limp|damp 20`: what the motors do 20 ms after the last command;
  unknown for the real firmware);
- keeps the joint log (`--log-joints`) and the per-slot witness (`--witness-slots`).

## A. `g1_posture` (stages 2b and 3), `scripts/posture_matrix.py`, every scenario 3 times, rehearsal unless named
| criterion | |
|---|---|
| P1 | nothing before the operator's last line; nothing at all when it must refuse |
| P2 | every command within its envelope, per slot: posture: kp and kd at most the configured, tau_ff = 0, \|dq\*\| ≤ v_ref_max, q\* within the joint range; joint test: every other slot pure damping (kp 0, tau 0, dq 0, kd = kd_damping), the tested slot kp ≤ 10, \|tau_ff\| ≤ the amplitude |
| P3 | the applied torque (joint log) changes per 1 ms step by at most 1 N m on every joint while the program commands, except at the switch to damping |
| P4 | `posture_hold`: every joint within 0.10 rad of the standing posture for the last 2 s of the hold (the controller's start condition) |
| P5 | a fault or Ctrl-C: damping on every slot within 14 ms (the stream's 10 ms plus a tick) or 4 ms (a motor fault, a signal), only damping afterwards, the end after `abort_damping_s` ± 0.1 s (another writer: the certifier's path, the end 1.0 to 1.2 s after its first damping); the last command damping in every run |
| P6 | the exit code: 0 done, 1 refused, 2 aborted, 130 stopped |

Scenarios: `posture_hold` (8 s hold) under each command-loss model; `posture_sigint` (during the move);
`posture_stream_lost`, `posture_stream_frozen` (during the move) under each loss model; `posture_motor_fault`;
`posture_publisher_appears` (another writer during the move: certifier, discovery: damping within 200 ms); refusals:
`controller_active`, `competing_publisher`, `wrong_code`, `code_only` (rehearsal: the code without POSTURE), `no_terminal`;
joint tests: pulse and step on the left knee, the left ankle pitch and the left elbow.

## B. `g1_dds_control --supported-start`, `scripts/handover_test.py`, every scenario under each loss model
The hoist is elastic (3 kN/m: 10.5 cm of stretch under the whole weight; an assumption). After the posture is held it is lowered
by 0.33 m in 5 s (the feet on the floor at about 0.30 m; 3 cm further the legs carry about 28 % of the weight); GROUND is typed 1 s
later; HANDOVER when READY is shown; the hoist is then lowered to 0.48 m (slack) and the controller stands. (Amended before any
run: a stiff rope of 20 kN/m would put two thirds of the weight on the legs per centimetre of lowering.)
**Amended before the acceptance runs (2026-12-18, 19:40), from the experiment of part C:** the hoist attached straight above the
robot's centre of mass (a harness adjusted so that the robot hangs upright: with the attachment above the torso it swung by 0.1
rad); it is lowered to 0.375 m, not 0.33 m: the controller can take over only while the feet carry about 50 to 85 % of the weight
(with more on the support its plans are rejected and the supervisor falls back; with less the posture stage cannot balance the
robot), and READY now requires the feet's share estimated from the knees' torques to lie in 50 to 90 %. Timing: lowered from 28
to 33 s, GROUND at 34.5 s, slack from 48 to 53 s, the run 60 s. The estimator's readiness: its tilt within 0.05 rad of the IMU's, its speed below 0.1 m/s,
both low-passed over 0.2 s (0.02 rad flickered with the measured IMU frame offset, 18 mrad). Simulated joint friction 0.3 N m.
| criterion | |
|---|---|
| H1 | one writer: from our first command to our last, no gap over 20 ms; no other writer |
| H2 | nothing before the start confirmation; before HANDOVER every command is the posture stage's (tau_ff = 0, kp ≤ the posture's on every slot) |
| H3 | the handover adds no jump: the largest per-step change of the applied torque during the blend is at most the larger of the largest in the 2 s of posture hold before it and in the 2 s of controller-only standing after it |
| H4 | supported standing: for the last 5 s the hoist slack (tension < 5 % of the weight), the robot upright (tilt < 0.1 rad), its feet carrying at least 90 % of its weight, no damping before the end |
| H5 | damping as the last word |
| H6 | faults: the stream lost in the shadow or in the blend, Ctrl-C in the move, the shadow or the blend, another writer in the shadow: damping on every slot within 14 ms (200 ms for another writer), only damping after; the robot does not fall below 0.45 m (the hoist catches it) |
| H7 | a controller failure during the blend (loopback test option `--fail-controller-at`): back to the posture stage within 0.25 s (w at 0, the posture stage's commands), no damping, the robot held |

## C. `g1_commissioning_sim` (lockstep, simulation only)
The whole sequence (limp, damping, joint tests, posture, lowering, GROUND, shadow, HANDOVER, supported standing) on 20 seeds
with the sensor profile `hardware` (D-071): **standing** at the end in every seed, the handover adding no jump (H3), no posture
or joint-test fault. Reported besides, not judged: at which share of the weight the hoist carries at the blend the controller
can take over (the experiment of D-075).

**Added before the acceptance runs (2026-12-18, 20:25), after the independent review (D-075):** the robot's motion controller
re-enabled during a run (`--motion-mode-at`): `posture_controller_reactivated` (A) and `controller_reactivated_in_shadow` (B, under
each loss model): exit 5, damping on every slot within 700 ms (the mode is asked every 0.5 s), only damping after, the end as
for a fault (A: 2 s of the posture stage's damping; B: the controller's last word at once). The controller's refusals now include
`--hardware` without `--supported-start`.


**Amendments to the test (not to the criteria), 2026-12-19 evening:** (1) H6 for the stream lost in the shadow: the event's time
from the plant's publication offset (a silenced plant publishes nothing at or after the event: the old judge found no onset). (2)
Another writer in the shadow: exit 2 accepted besides 3 (the simulated robot's own controller acts on the joints before discovery
sees its writer; the posture stage's error bound ends the run first; H6 names no exit code). (3) The marker of the blend is its
own line ("HANDOVER: the commands pass"), not "HANDOVER:", which the READY line contains. (4) New scenario `shadow_only` (step 5a
of `scripts/lab_session.sh`). Results: `docs/ROBOT_BUILD.md`, evening checks.
