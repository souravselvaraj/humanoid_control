# Physical commissioning: checklist by stage

**State: stage 1 (read-only) done on 2026-12-16, results in `docs/HARDWARE_FINDINGS.md`. No later stage has been authorized.** Every stage needs its own explicit authorization by the owner after the results of the one before have been reviewed (PLAN §13). Nothing in this repository can command a robot today: the command channel accepts only the loopback interface and refuses DDS domain 0, without any switch to lift it. Lifting it is part of stage 2 and a reviewed code change, not a convenience.

**Damping is the reaction to every fault, latched until an operator arms again. It is not a recovery strategy:** a free-standing robot falls within half a second (D-052, D-068). It is meant for a robot on a support. Stages 2 to 5 are for a supported robot only; this document does not cover free standing or walking without support.

## Stage 0: software (this laptop, simulated robot)
Acceptance: `docs/DEPLOYMENT_ACCEPTANCE.md`; results and open items: `docs/DEPLOYMENT_READINESS.md`.

### The laptop, every time a controller runs
- [ ] No other heavy program. The controller refuses to start while tasks wait for a CPU more than 2 % of the time; it cannot prevent a program from starting later (the robot then gets damping).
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
- [ ] What Unitree's controller commands on `rt/lowcmd` (readable without sending): gains, torques, rate.
- **Stop** (remote, emergency stop): any motion that was not asked for. Nobody within reach of the robot; hands off the joints.

## Between stages 1 and 2: to obtain, not to guess
- [ ] **Questions to Unitree,** see `docs/MOTOR_LIMITS.md`: motor limits, ankles in PR mode, LowCmd timeout and checksum handling, releasing and restoring the robot's own controller, frame of the IMU's quaternion.
- [ ] The emergency stop: which function, what it does to the motors, whether it needs the network.
- [ ] A support arrangement approved by the lab: load rating for at least the robot's weight with a margin set by the lab, no contact of the feet or with the feet just above the ground, limits of motion, who stands where.
- [ ] **Software that does not exist yet and has to be reviewed before use:**
  1. the launch gate (PLAN §13): `--hardware --i-understand`, deployment id, `mode_machine`, interactive confirmation; a build that can command the robot only in this way;
  2. a program for stage 2 that contains no walking controller: damping, and one joint at a time, with a certifier configuration of its own whose limits are those of the table below;
  3. the read-only recorder running beside it (exists: `g1_hw_observe --raw`).

## Stage 2: first commands, robot fully supported, feet free
**Draft for review. All numbers in this section are proposals,** chosen below what Unitree's own programs for this robot use (damping 3 N m s/rad on every joint; legs 60 to 150, ankles and arms 40 N m/rad; `unitree_rl_lab` 4960b84, `unitree_sdk2` 21d0a3b), not measured limits. Three people: one at the laptop, one who does nothing but hold the emergency stop, one at the support. Nobody touches the robot while motors are commanded, except in step 3 where it is said. One step per authorization; after each: stop, look at the recording, write down the result, then decide on the next.

| step | what | passes if | stop and go back if |
|---|---|---|---|
| 0 | read-only recording for 1 min, as in stage 1 | revision 4, PR mode, no checksum fault, longest gap under 5 ms, temperatures as before (31 to 44 °C) | anything differs from 2026-12-16 |
| 1 | emergency stop, tested under the robot's own controller by the person who will hold it | motors go limp at once, every time of three | it needs a second try |
| 2 | the robot's own controller released by Unitree's procedure (owner, remote or app) | `g1_hw_observe` shows **no publisher on `rt/lowcmd`** for 10 s; the limbs hang limp | a publisher remains or comes back. Our controller would refuse to arm; that refusal is not to be worked around |
| 3 | damping only: kp 0, torque 0, kd 2, 500 Hz, 60 s; one person moves one arm and one leg slowly by hand | resistance to motion, none at rest; `tau_est` ≈ −2 × joint speed in sign and size | any motion by itself, any sound or vibration, a joint over 60 °C |
| 4 | **the stream ends** while a hand moves a joint slowly: regular end, then `kill -9`, then the cable pulled; three times each | the time until the resistance goes or stays is known and the same each time | the robot holds the last command for longer than 0.1 s: then no torque or position command before that is solved |
| 5 | one damping message with a wrong checksum every second | no effect on the resistance | any effect |
| 6 | second publisher started on purpose (the laptop's own test program) | our program damps and disarms | it does not |
| 7 | one joint at a time, the others damped: torque pulses of 0.5, then 1 N m for 0.2 s; wrist roll first, then elbow, shoulder, ankle, waist, knee, hip | direction as in the model, `tau_est` follows; delay from command to effect recorded | wrong direction, motion over 0.3 rad, another joint reacting |
| 8 | the same joints: position steps of 0.05 rad at kp 10, kd 1, torque limit 5 N m | settles without oscillation; friction and `tau_est` recorded | oscillation, or a steady error beyond 5 N m / 10 N m/rad |
| 9 | every watchdog once: frozen states, controller stopped, laptop suspended | damping in the times of `docs/DEPLOYMENT_ACCEPTANCE.md` | any other reaction |

**What stage 2 has to answer before stage 3 is discussed:** the firmware's reaction to a stream that ends (step 4), the delay (7), the sign and scale of `tau_est` (3, 7, 8).

## Stage 3: posture, supported
- [ ] Low-gain joint hold, gains raised in steps; temperatures logged. (The supervisor's hold of 300 N m/rad is a simulation value, several times Unitree's example; not before the motor limits are known.)
- [ ] Gravity compensation in the air: drift per joint shows errors of mass and zero offsets.

## Stage 4: ground contact, supported
- [ ] Standing with the support still carrying part of the weight; load transferred in steps.
- [ ] Contact assumptions: sole dimensions, friction, flatness, compliance (the EKF's model of the sole, D-060).
- [ ] Damping from this state: the support must catch the robot.

## Stage 5: stepping in place, supported
Only after a review of stages 1 to 4 against the simulation.

## Stop rules, all stages
Any of these ends the session: an unexpected motion, a sign or name that does not match, a fault code of a motor, a temperature limit, a checksum fault, a gap over 10 ms in the states, a damping nobody asked for, any doubt of anybody present. What happened is written down before the next attempt.
