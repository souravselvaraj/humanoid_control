# Physical commissioning: checklist by stage

**State: stage 1 (read-only) done on 2026-12-16, results in `docs/HARDWARE_FINDINGS.md`. No later stage has been authorized.** Every stage needs its own explicit authorization by the owner after the results of the one before have been reviewed (PLAN §13). Nothing in this repository can command a robot today: the command channel accepts only the loopback interface and refuses DDS domain 0, without any switch to lift it. Lifting it is part of stage 2 and a reviewed code change, not a convenience.

**Damping is the reaction to every fault, latched until an operator arms again. It is not a recovery strategy:** a free-standing robot falls within half a second (D-052, D-068). It is meant for a robot on a support. Stages 2 to 5 are for a supported robot only; this document does not cover free standing or walking without support.

## Stage 0: software (this laptop, simulated robot)
Acceptance: `docs/DEPLOYMENT_ACCEPTANCE.md`; results and open items: `docs/DEPLOYMENT_READINESS.md`.

### The laptop, every time a controller runs
- [ ] No other heavy program. The controller refuses to start while tasks wait for a CPU more than 2 % of the time; it cannot prevent a program from starting later (the robot then gets damping).
- [ ] On mains power; not allowed to sleep: a sleeping laptop stops sending commands, and what the robot does then is unknown. Start it like this (no privileges; keeps the MPC off the two low-power cores, D-070):
  ```bash
  systemd-inhibit --what=sleep:idle:handle-lid-switch --why="robot controller" taskset -c 0-13 build/release-sdk2/apps/g1_dds_control --deployment DIR ...
  ```
- [ ] Ctrl-C in its terminal, closing that terminal, `kill -TERM` or the regular end sends damping last. **`kill -INT` from another terminal does nothing** (the wrapper ignores it). The emergency stop of the robot comes before any of these. `kill -9`, a crash, a power cut and a pulled cable do not.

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
- [ ] Offline: the estimator run on the recordings (no controller), to see that it accepts the real noise.

**Compare with what the simulation assumed** (D-046, D-060): encoder noise 1–2 mrad, dq 20–40 mrad/s, gyro 5–10 mrad/s, accelerometer 50–100 mm/s², orientation 2–4 mrad; biases 2 mrad, 5 mrad/s, 0.05 m/s², 5 mrad. Larger values: back to simulation first.

## Between stages 1 and 2: to obtain, not to guess
- [ ] Motor limits from Unitree: continuous and peak torque, speed, ankles in PR mode in particular. `certifier.conf` holds simulated values.
- [ ] What Unitree documents about LowCmd: timeout behaviour, checksum handling, `mode` per motor, how its own controller is released (its example uses the motion switcher service) and restored.
- [ ] The emergency stop: which function, what it does to the motors, whether it needs the network.
- [ ] A support arrangement approved by the lab: load rating for at least the robot's weight with a margin set by the lab, no contact of the feet or with the feet just above the ground, limits of motion, who stands where.
- [ ] The launch gate (PLAN §13): `--hardware --i-understand`, deployment id, `mode_machine`, interactive confirmation; a build that can command the robot only in this way. Reviewed before use.

## Stage 2: first commands, robot fully supported, feet free
- [ ] Emergency stop tested first, with motors enabled in the robot's own controller, by the person who will hold it.
- [ ] Damping only (kp = 0, tau = 0, small kd), one message stream at 500 Hz, then the stream ended: **what does the firmware do when commands stop?** Held torque, damping, or off, and after what time.
- [ ] The same after killing the process (SIGKILL) and after unplugging the network cable.
- [ ] One message with a wrong checksum inside a damping stream: ignored or not.
- [ ] Round-trip latency: command to its effect in `LowState`, distribution over 1 min.
- [ ] One joint at a time, small torque or low-gain position steps: direction, zero, `tau_est` against the command, friction, response time.
- [ ] Every watchdog once on purpose, as in the simulated matrix: frozen states, stopped controller, second publisher.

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
