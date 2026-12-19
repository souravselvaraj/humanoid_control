# Physical commissioning: checklist by stage

**State: stage 1 (read-only) done on 2026-12-16, joint zeros by hand on 2026-12-17 (`docs/HARDWARE_FINDINGS.md`). No later stage has been authorized. Stage 2a has a program, validated on loopback only.** Every stage needs its own explicit authorization by the owner after the results of the one before have been reviewed (PLAN §13). **Default builds cannot command a robot:** the command channel accepts only the loopback interface and refuses DDS domain 0. **The robot build can** (preset `robot`, `HC_ROBOT_NETWORK=ON`; D-074, `docs/ROBOT_BUILD.md`): `g1_stage2a_damping` and `g1_dds_control` with `--hardware --interface IFACE`, behind a launch gate and a typed confirmation. Built on the owner's permission of 2026-12-18 for use with the robot in its support, on the review branch `hw/robot-network-build`; **not run on the robot**; the owner reviews it before the first run.

**Damping is the reaction to every fault, latched until an operator arms again. It is not a recovery strategy:** a free-standing robot falls within half a second (D-052, D-068). It is meant for a robot on a support. Stages 2 to 5 are for a supported robot only; this document does not cover free standing or walking without support.

## Stage 0: software (this laptop, simulated robot)
Acceptance: `docs/DEPLOYMENT_ACCEPTANCE.md`; results and open items: `docs/DEPLOYMENT_READINESS.md`.

### The laptop, every time a controller runs
- [ ] No other heavy program, and the laptop not swapping (D-073: two runs beside heavy swapping failed; for one of them the cause is open). The controller refuses to start while tasks wait for a CPU or stall on memory more than 2 % of the time; it cannot prevent a program from starting later (the robot then gets damping).
- [ ] On mains power; not allowed to sleep: a sleeping laptop stops sending commands, and what the robot does then is unknown. Start it like this (no privileges; keeps the MPC off the two low-power cores, D-070):
  ```bash
  scripts/start_controller.sh build/release-sdk2/apps/g1_dds_control --deployment DIR ...
  ```
- [ ] Ctrl-C in its terminal, closing that terminal, `kill -INT`, `kill -TERM` or the regular end sends damping last. (The started process is the controller itself; until 2026-12-17 it was `systemd-inhibit`, which ignored `kill -INT`.) The emergency stop of the robot comes before any of these. `kill -9`, a crash, a power cut and a pulled cable do not.

## Stage 1: read-only observation (`docs/HARDWARE_READONLY.md`)
No command is sent; DDS discovery announces the laptop.
- [ ] Robot revision: `mode_machine` = 4, otherwise stop: the model, the masses and the limits are another robot's.
- [ ] Ankle mode: `mode_pr` = 0.
- [ ] Firmware: version field, Unitree's version string, date. Message layout and checksum agree with SDK commit 21d0a3b (0 checksum faults).
- [ ] Encoders: noise at rest (standard deviation of q and dq per joint, from `still.raw`), zero posture against the URDF, repeatability after moving a joint and back.
- [ ] Joint names and directions: all 23 by `--guide`.
- [ ] IMU: axes and signs, noise and bias at rest over 10 min, consistency of the quaternion with the integrated gyro.
- [ ] `tau_est` at rest without torque: offset per joint.
- [ ] Packet statistics over 10 min: rate, P99 and longest gap, lost ticks, clock drift against the laptop.
- [ ] Who publishes on `rt/lowcmd` and `rt/lowstate`.
- [x] Offline: the estimator run on the recordings (no controller), to see that it accepts the real noise: done (D-071), without ground contact.

**Compare with what the simulation assumed** (D-046, D-060): encoder noise 1–2 mrad, dq 20–40 mrad/s, gyro 5–10 mrad/s, accelerometer 50–100 mm/s², orientation 2–4 mrad; biases 2 mrad, 5 mrad/s, 0.05 m/s², 5 mrad. Larger values: back to simulation first.

## Stage 1b: read-only, the robot standing under its own controller (PROPOSED, not authorized)
The same observation as in stage 1, nothing sent, while the robot stands on a level floor and perhaps steps in place **under Unitree's controller, operated by the owner with the remote** and secured by the support. It is the cheapest way to data that no simulation gives, before any command of ours:
- [ ] Ground contact with the real soles: does the estimator accept it (`g1_estimator_replay FILE --assume standing`: no foot gated, velocity near zero)?
- [ ] Which frame of the IMU is the pelvis's (D-071): the legs' vertical against the quaternion and the accelerometer; as good as the encoders' zeros.
- [ ] Sensor noise and vibration with driven motors; so far it is known at rest only.
- [ ] `tau_est` while standing against the model's gravity torques: scale and sign per joint.
- [ ] What Unitree's controller commands on `rt/lowcmd` (readable without sending): gains, torques, rate. **Optional and named in the
  request:** it adds a reader to the robot's own controller's writer while it balances; whether the SDK's readers are best-effort
  is not visible in its headers (`RECORD_LOWCMD=1 scripts/standing_session.sh`, off by default).
- **Stop** (remote, emergency stop): any motion that was not asked for. Nobody within reach of the robot; hands off the joints.

## For every stage from 2a on
- **Authorization:** one stage, by the owner, in writing, after the review of the one before. The first transmission to the
  robot's network (even the read-only tool's mode query) is such an authorization of its own.
- **People:** the **operator** at the laptop, who starts and ends; the **stop holder**, who holds the emergency stop and does
  nothing else; the **support person**, who watches the support and the robot's limbs. Nobody within reach of a commanded limb.
- **Support:** approved by the lab for the robot's weight (32 kg) with the lab's margin; the robot cannot fall or swing into
  anything; stages 2a to 3 with the feet free in the air.
- **Emergency:** the stop holder presses at any doubt of anybody present. Then: nobody approaches until the motors are seen to
  be off; the operator ends the program; the recording is kept; the next attempt waits for the review of what happened.
- **Recording:** `g1_hw_observe --raw` beside every program; temperatures, faults and gaps checked after every run.
- **Stop rules (any stage):** an unexpected motion, a sign or name that does not match, a motor fault code, a temperature above
  60 °C (a proposal; Unitree's limit unknown), a checksum fault, a gap over 10 ms in the states, any doubt of anybody present.

## Between stages 1 and 2a: to obtain, not to guess
- [ ] **Questions to Unitree,** `docs/MOTOR_LIMITS.md`: motor limits, ankles in PR mode, LowCmd timeout and checksum handling,
  releasing and restoring the robot's own controller, the IMU's quaternion frame.
- [ ] The emergency stop: which function, what it does to the motors, whether it needs the network.
- [ ] The support arrangement, approved by the lab (above).
- [ ] **The robot build reviewed by the owner** (`docs/ROBOT_BUILD.md`; built 2026-12-18 on the owner's permission, D-074): stage 2a
  and the controller with `--hardware`, the launch gate, `--dry-run`. Its loopback results are in that file.
- [ ] Controller ownership (`docs/CONTROLLER_OWNERSHIP.md`): how the robot's own controller is released and restored on this
  firmware.

## Dry run on the robot, Unitree's controller as it is (AUTHORIZED by the owner on 2026-12-19; run by the owner)
`scripts/dry_run_session.sh IFACE` (about 45 s; rehearsed on loopback, `bench_results/rehearsal_dryrun_*`): listens 10 s (who writes
on rt/lowcmd, do commands arrive), records 10 s of states, then `g1_stage2a_damping --hardware --dry-run`: asks the motion
controller's mode (CheckMode), creates no writer, sends no command, and reports every condition once a second. With Unitree's
controller running it is expected to refuse. It shows the controller's name as CheckMode reports it, its writer as discovery
names it, and the rate of its commands: what the release must change before stage 2a. The release itself is not authorized.

## The release in Developer Mode (program built 2026-12-19; run by the owner on 2026-12-19, released at the first attempt)
Measured: Developer Mode (switched with the remote) stops the robot's controller's commands, but its mode service still answers
"ai", and every gate refuses. `build/robot/apps/g1_release_mode --hardware --interface IFACE`, run by the operator with the robot
hanging in its support, feet free, in Developer Mode: checks that nobody writes and no LowCmd arrives, asks for the code and
RELEASE, calls ReleaseMode (at most 5 times, 5 s apart) until the mode service answers no mode. Then the dry run again: READY
expected. Back to normal: a reboot. Loopback test: `scripts/release_mode_test.py` (6 situations, 6 pass).

## Stage 2a: damping only, robot fully supported, feet free (program exists, loopback-validated: `scripts/stage2a_matrix.py`)
**Prerequisites:** the items above; stage 1 repeated for 1 min the same day with the same result; the robot's own controller
released by its operator (`docs/CONTROLLER_OWNERSHIP.md`); the dry run of step 2 READY.
**Program:** the robot build's `build/robot/apps/g1_stage2a_damping --config humanoid_examples/humanoid_g1/config/stage2a_damping.conf
--hardware --interface IFACE --log PREFIX`; the operator types the shown code, then `DAMPING ONLY`.
**What the program does:** `g1_stage2a_damping`: kp 0, tau 0, dq 0, kd 1 (knees 2; Unitree's example gains, capped at 3) on every
joint, every 2 ms, for at most 120 s (30 s configured), only after the operator types the shown code; silence on any fault.
**Every 2a run ends with the robot receiving no more commands.** Its last command is damping, and with the feet free and the
robot carried by its support, a joint that then goes limp or keeps its damping moves only under its own weight. That is why the
end of a 2a run is not the separately reviewed command-loss test below: nobody handles the joints at that moment, and nothing
depends on what the firmware does.

| step | what | passes if | abort if |
|---|---|---|---|
| 0 | read-only for 1 min | revision 4, PR mode, no checksum fault, longest gap under 5 ms, temperatures as on 2026-12-16 | anything differs |
| 1 | emergency stop under the robot's own controller, three times, by the stop holder | motors limp at once every time | a second try needed |
| 2 | the robot's own controller released by its operator; then `g1_stage2a_damping ... --hardware --interface IFACE --dry-run` (asks CheckMode, creates no writer, sends nothing) | READY: stream, revision, nobody else on rt/lowcmd (discovery and traffic), controller released | refused for any reason; a writer that comes back |
| 3 | `g1_stage2a_damping`, 30 s, nobody touches the robot | the limbs settle; no motion by themselves; `tau_est` ≈ −kd × joint speed (sign and size within 50 %) on the joints that move | any motion not explained by gravity, any sound, a joint over 60 °C |
| 4 | the same, and the support person moves one wrist slowly by hand (stage 2a's only touch, the arm farthest from the legs) | resistance proportional to speed, none at rest | resistance at rest, or growing with time |

## Separately reviewed before it runs: what the firmware does when commands stop
Not part of 2a or 2b. **Why separate:** it is the one test whose outcome is unknown and whose bad outcome (the motors holding a
torque, or jumping when commands resume) matters. **Prerequisites:** 2a passed; Unitree's answer to question 4 read; a written
procedure reviewed by the owner. **Proposed method, to be reviewed:** damping as in 2a, then the stream ended three ways (the
program's regular end, `kill -9`, the cable pulled), three times each, the joints watched in the recording and by a hand on a
wrist only. **Passes if** the time until the joints are limp or damped is the same each time and known. **Abort** at any motion.
**Consequence:** if the firmware holds a torque after commands stop, no stage beyond 2b until that is solved.

## Stage 2b: one joint at a time, robot fully supported, feet free (program: the robot build's `g1_posture --joint`, D-075; loopback-validated, for review)
**Prerequisites:** 2a and the command-loss test passed; `g1_posture` reviewed by the owner.
**Program:** `build/robot/apps/g1_posture --deployment DIR --config humanoid_examples/humanoid_g1/config/posture.conf --joint NAME
--test pulse|step --hardware --interface IFACE --log PREFIX`, beside `g1_hw_observe --raw` (the recording for the analysis); the
operator types the code, then the joint's name. One joint commanded, every other one damped (kd 1); a fault: damping 2 s, the end.
| step | what | passes if | abort if |
|---|---|---|---|
| 1 | torque pulses 0.5 N m, then 1 N m, 0.2 s; wrist roll, elbow, shoulder, ankle roll, ankle pitch, waist, knee, hip | direction as in the model; `tau_est` follows; delay from command to effect recorded | wrong direction, motion over 0.3 rad, another joint reacting |
| 2 | position steps of 0.05 rad, kp 10, kd 1, torque bound 5 N m | settles without oscillation; friction and `tau_est` recorded | oscillation; a steady error beyond 5 N m / 10 N m/rad |
| 3 | ankles: pitch and roll together, small torques, to see the PR coupling (`docs/MOTOR_LIMITS.md`) | the measured pair of torques matches the commanded | one axis reacting to the other's command |
**Answers needed before stage 3:** delay; sign and scale of `tau_est`; friction per joint; the ankle coupling.

## Stage 3: posture, robot supported, feet free (program: the robot build's `g1_posture --posture`, D-075; loopback-validated, for review)
**Program:** `build/robot/apps/g1_posture --deployment DIR --config .../posture.conf --posture --hardware --interface IFACE --log
PREFIX`; typed: the code, then POSTURE. The gains rise for 2 s without motion, a bounded reference brings the joints to the
deployment's standing posture, then a hold (PD, no feedforward). Its gains are first values for simulation: to be set from 2b.
**Prerequisites:** 2b; Unitree's motor limits; the supervisor's hold gains (300 N m/rad, 5 N m s/rad in simulation) reduced to what
2b shows to be safe. **What:** the joints held in the standing posture at low gain, raised in steps; then gravity compensation
in the air. **Passes if:** steady errors under 0.05 rad at the final gains; temperatures under 60 °C after 5 min; the drift of
gravity compensation explained by the measured friction and zero offsets. **Abort:** oscillation, temperature, a drift that grows.

## Stage 4: standing and load transfer, supported (program: the robot build's `g1_dds_control --hardware --supported-start`, D-075)
**Program:** `scripts/start_controller.sh build/robot/apps/g1_dds_control --hardware --interface IFACE --deployment
humanoid_examples/humanoid_g1/deployment/laptop_v3 --supported-start --posture-config .../posture.conf --duration 120 --log
PREFIX`, in the lab session as steps 5a and 5b of `scripts/lab_session.sh`. Typed: the code and the deployment's id (the posture
stage starts, the robot hanging, feet free); GROUND once POSTURE HELD is shown and the support has been lowered until the feet
stand on the floor (GROUND typed earlier is harmless: READY waits for the window below); HANDOVER once READY FOR HANDOVER is shown,
which needs the feet to carry 50 to 90 % of the weight (stop lowering inside that range; with more on the support the controller
cannot take over, with less the posture stage cannot balance the robot, D-075). Once a second the terminal shows the joint
furthest from the standing posture (POSTURE HELD needs every joint within settled_error, 0.08 rad), the feet's share while the
support is lowered, and after GROUND the readiness condition still missing.
**How a run ends (decided 2026-12-19 for the lab session, replacing the reverse handover as a prerequisite):** every end is
damping (warned at 30, 15 and 5 s). So after HANDOVER the support is lowered only until it just carries nothing, and stays
**nearly taut**; it is **never raised while the controller runs** (taking the weight back with the support while the controller
stands fails in simulation above about half the weight: the estimator and the controller lose the robot, a jump of up to 98 N m in
one tick, D-075). Damping at the end then lets the robot sink into the support by its slack plus the support's own stretch under
the whole weight. Simulated (`g1_commissioning_sim --end-damping-at 50`, seed 5103, hoist 3 000 N/m attached 0.4 m above the
centre of mass, damping kd 2 as the deployment's certifier, after the controller stood 8 s on its own, the hoist lowered 0.41 to 0.48 m, i.e. just slack (0 N) to about 0.07 m of slack):
the base sank 0.095 to 0.159 m, growing one to one with the slack; the hoist's peak 281 to 292 N (89 to 93 % of the weight: no load
above the weight); the largest tilt 0.26 to 0.30 rad. At zero slack the 0.095 m are the hoist's stretch under the weight (292 N at
3 000 N/m): **the lab support's stiffness sets that part** (unknown). Stiffer supports (same run, the handover with the hoist
carrying about 30 %; `bench_results/d75/end_damping_k*`): 10 000 N/m with 0, 1, 3 cm of slack: sank 3.0, 3.8, 5.9 cm, peak 95 % of
the weight, tilt up to 0.20 to 0.23 rad; 30 000 N/m: sank 1.2, 2.0, 4.2 cm, peak 95, 95, **116 %** (3 cm of slack on a stiff
strap catches the robot with more than its weight), tilt 0.18 to 0.21 rad. The controller took over at 31.0 s in every case. The
handover window (feet 50 to 90 %) is 0.4 W/k of hoist travel plus the legs' own give: 4 mm at 30 000 N/m, 13 mm at 10 000 N/m. The reverse handover (back to the posture stage before the end) stays the better end; not built.
**Step 5a, the shadow only (no HANDOVER):** the same run up to READY FOR HANDOVER; then the support raised until the feet are free
(only the posture stage's joint PD runs: no estimator or controller acts), and Ctrl-C. Recorded beside it (`g1_hw_observe`, host
monotonic clock as the controller's `ticks.csv` `start_ns`). Checked before 5b: `g1_estimator_replay stage4_shadow.raw
--deployment .../laptop_v3 --assume standing --from S --until S` over the time the feet stood (the legs' tilt against the IMU's:
stage 1b's check, which was never run, D-071); the shadow controller's plans accepted (`stage4_shadow.mpc.csv`); the feet's
share as shown against what the support person saw.
Readiness, every transition and its abort: `humanoid_hw/handover.hpp`; acceptance on loopback: `docs/POSTURE_HANDOVER_ACCEPTANCE.md`.
**Prerequisites:** 3 with every joint settled (its hold shows the furthest joint once a second); 5a's checks; Unitree's motor
limits (OPEN: `laptop_v3` uses the lower ankle limit); **the supervisor's hold gains reduced to what 2b shows safe (OPEN):** after
HANDOVER a hold-type fault (stale policy, controller failures, a joint at its limit, ...) commands kp 300, kd 5 N m/rad on all 23
joints, wrists included, the feedforward dropped in one tick (SafetySettings defaults; `certifier.conf` admits kp up to 300
for it; Unitree's examples use 40 to 100); never run on the robot; 2b and 3 stay at 150 or below. Stage 1b (standing under
Unitree's controller, never run): its check, the legs' tilt against the IMU, done instead by 5a's replay (PROPOSED).
**Passes if:** READY FOR HANDOVER reached; at each step the estimated tilt within 0.02 rad of the legs' and the IMU's; no foot
gated by the estimator; no supervisor fault; the controller standing (CONTROLLER: standing). **Abort:** any damping before the end,
any foot lifting, a tilt over 0.05 rad. **Damping from this state** happens at every end (above).
**Changed on 2026-12-19 for the lab session, each the owner's decision (PROPOSED, not approved):** (1) the end of a run: the support
kept nearly taut and never raised while the controller runs, instead of a reverse handover; this drops the pass criterion "the
support taking the weight back without a jump", which that rule forbids; (2) stage 1b replaced by 5a's replay; (3) the shadow-only
run 5a before the first handover; (4) whether the kp 300 hold may act on the robot in 5b, or 5b waits for a hardware fallback
profile (stage 4 then ends at 5a).

## Stage 5: stepping in place, supported (no program yet)
**Prerequisites:** 4, and a review of stages 1 to 4 against the simulation. **What:** stepping in place for 10 s, then 60 s, the
support slack but ready. **Passes if:** every step taken, no supervisor fault, foot timing within the simulation's spread.
**Abort:** a stumble, a foot not lifting, any damping. Walking and free standing are not covered by this document.

## After every stop
What happened is written down, with the recording, before the next attempt.
