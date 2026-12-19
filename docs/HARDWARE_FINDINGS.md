# What the physical robot has shown

Read-only. Recordings are local (`bench_results/robot_*`, with SHA256SUMS) and can be read again with `g1_hw_observe --replay`.

## 2026-12-16, 16:18: first contact, 10 s, robot in zero-torque mode (`robot_check_20261216_161844`)
Owner connected the robot by cable and asked for the check. No command was sent.

| question | answer |
|---|---|
| revision, ankle mode | `mode_machine` 4 (g1_23dof_rev_1_0, this project's model), `mode_pr` 0 (PR) |
| message layout and checksum | 0 of 10 479 messages with a wrong checksum: layout and CRC are those of SDK commit 21d0a3b |
| slots of a 29-DoF robot (13, 14, 20, 21, 27, 28), 29 to 34 | silent, mode 0 |
| motor fault codes, temperatures, supply | none; 31 to 40 °C; 52.5 V |
| rate | 1 052 messages per s (one every 0.95 ms); `tick` counts milliseconds (1.00001 ms of the laptop's clock) |
| gaps | P99 1.30 ms, longest 2.0 ms; 3 ticks skipped |
| repeated ticks | every twentieth message has the tick of the one before, with new data |
| publishers on `rt/lowstate` | one: `basic_service` on the robot |
| publishers on `rt/lowcmd` | **one: `humanoid` on the robot, its own controller, also in zero-torque mode** |
| encoder noise at rest | q 0.01 mrad, dq 8 mrad/s (largest 19): less than simulated (1 to 2 mrad, 20 to 40 mrad/s) |
| gyro | noise 10 to 11 mrad/s, mean −3.0, 2.1, −1.1 mrad/s: as simulated |
| accelerometer | noise 0.04 to 0.05 m/s², \|a\| = 9.70 m/s² |
| orientation against accelerometer | **19 mrad apart**; simulated biases: 5 mrad each. Not known which of the two is off, nor whether the robot hung quite still |
| heading | drifted 8.6 mrad in 10 s |
| `tau_est` without torque | up to 0.22 N m, in steps of 0.09 |

**Consequences, before any command:**
1. The controller in its present form would refuse to start: it wants a multiple of 500 messages per s within 2 %, and 1 052 is 5 % off. It must count ticks that advance (1 000 per s). It counts as a change of the judged program: acceptance again.
2. The robot's own controller has to be released by Unitree's procedure first; ours does not arm while anyone else publishes on `rt/lowcmd`.
3. The orientation error has to be looked at with the recordings of the full session.

## 2026-12-16, 16:23: full session, ended by the owner after step 2 (`robot_20261216_162309`)
**Step 1, untouched, 60 s:** as in the first contact, with better statistics.
| | measured | simulated |
|---|---|---|
| encoder noise q / dq | ≤ 0.03 mrad / median 8, largest 18 mrad/s | 1 to 2 mrad / 20 to 40 mrad/s |
| gyro bias / noise | −3.1, 1.6, −1.8 / 6 to 8 mrad/s | 5 / 5 to 10 mrad/s |
| accelerometer noise; magnitude | 0.04 to 0.05 m/s²; 9.696 m/s² | 0.05 to 0.10 m/s² |
| orientation against accelerometer | 18.9 mrad: −10 in forward tilt, −16 in roll, the same in all three recordings | biases of 5 mrad and 0.05 m/s² |
| heading drift | +0.25 mrad/s | – |

- The 19 mrad are steady, also while the robot was tilted by 5° (18.5), so they are an offset, not noise. An accelerometer bias of 0.10 and 0.15 m/s² would explain them, and so would an orientation that is off by 1°. Open; it needs larger tilts in several directions.
- **Gaps of 11 to 13 ms were this tool's, not the robot's.** It wrote the recording in the receiving thread. Reproduced on loopback (11 to 12 ms with recording, 2 to 3 ms without) and corrected: files are written by a thread of their own (3 to 4 ms). The controller writes no files while it runs.
- Gyro and orientation agree while moving (correlation 0.99 and better, scale 0.99 to 1.01 on all axes).

**Step 2, movements by hand:** not usable for the directions: 51 s without motion, then 4.6° backward and 4° to its right. Replaced by three short movements with a verdict each (`readonly_report.py --expect`, tested on synthetic recordings).

**Steps 3 and 4 (joints, 10 min):** not done yet.

## 2026-12-16, 16:38 to 17:04: movements, joints, ten minutes (`robot_20261216_163818`)
Run by the owner; robot in zero-torque mode on its support. No command was sent.

**Joints (step 3): all 23 answer with the model's name and sign,** and `dq` has the sign of the change of `q` in 99 % of the samples or more. Three joints were moved the wrong way or too little at first and repeated. The right shoulder roll was moved least (+0.10 rad against 0.08 of the next joint); its range during the session, −1.05 to +0.16, shows the same sign.

**Movements (step 2):** forward +12.3°, to its left +7.8°, turned to its left +79.7°: the orientation, the gyro and (for the tilts) the accelerometer agree on direction and, within 0.7°, on size. The IMU axes are those of the model.

**Zero positions,** from stops reached by hand and while hanging:
| | reached | URDF |
|---|---|---|
| both knees, straight | −0.087, −0.087 | −0.087 |
| left wrist +, right wrist − | +1.970, −1.974 | ±1.972 |
| elbows, bent | +2.076, +2.066 | +2.094 |
| ankle roll, left + and −, right + | +0.286, −0.257, +0.275 | ±0.262 |
- The zeros of knees, wrists and elbows fit the model to about 0.02 rad or better. The ankle roll joints go 0.01 to 0.02 rad beyond the URDF range. The other joints were not taken to a stop, so their zeros are not checked.

**Ten minutes untouched (step 4):** 1 052.6 messages per s on a 1 000.00 Hz tick, **longest gap 2.7 ms, none over 3 ms**, no measurable drift against the laptop's clock, no fault code, 33 to 44 °C, 51.2 V. Gyro bias −3.2, 1.4, −2.0 mrad/s; heading drift −0.2 mrad/s.

**Orientation against accelerometer: an offset fixed in the robot.** *(The explanation as an accelerometer bias at the end of this paragraph was wrong; see "Evaluation offline" below.)* Over headings from 17° to 102° the direction of the accelerometer differs from the orientation's by +9 and −16 mrad in body axes, with a spread of 2.5 and 1.4 mrad; seen in the world it would spread by 3 and 7. So it is a constant of the sensor (an accelerometer bias of about +0.09 and −0.15 m/s², or a small misalignment), not a wrong vertical. It is two to three times the 0.05 m/s² used in the simulations.

## Evaluation offline (2026-12-16 evening; `scripts/sensor_study.py`, `scripts/readonly_report.py`)
**Messages.** Sent every 0.95003 ms by the robot's clock, with jitter that does not accumulate (interval P1 to P99: 0.66 to 1.23 ms; neighbouring intervals correlate by −0.53, which is what independent jitter about a fixed schedule gives). `tick` is the same clock in whole milliseconds, taken before the jitter: 5.0 % of the messages repeat a tick, 0.015 % skip one. Every message carries new joint values. The IMU values are new in 85 % of the messages (gyro, quaternion) and 70 % (accelerometer), about 890 and 740 per second. Messages whose tick advanced: 1 000 per second, gaps P99 1.99 ms, longest 2.7 ms (10 min) and 3.2 ms (guided test).

**The 18 mrad between orientation and accelerometer are a rotation between frames, not an accelerometer bias.** This corrects the statement above. Two independent comparisons agree:
| | shift of the vertical, forward and left [mrad] |
|---|---|
| seen: quaternion minus accelerometer | −9, +16 |
| 1. the quaternion's rate against the gyro (no accelerometer): the quaternion's frame is rotated by (−16, −8, +2) ± 1 to 4 mrad against the gyro's; the part a rotation cannot explain is at most 3 | −8, +16 |
| 2. gyro and accelerometer alone (no quaternion), vertical fitted over six movements | quaternion −13, +14; accelerometer −4, −1 |
- The raw gyro and accelerometer share one frame, and the quaternion is reported in another, 18 mrad away.
- What remains for the accelerometer is (−0.04, −0.01) ± 0.01 m/s² horizontally, not (0.09, −0.15). Vertically −0.08 to −0.11 m/s², if gravity at the robot is 9.805 ± 0.02; a scale error of 1 % would look the same.
- **Not decided: which of the two frames is the pelvis's.** Either the quaternion is corrected for the way the IMU is mounted and the raw values are not, or the other way round. It takes a reference outside the IMU: the robot standing on a level floor, with the leg kinematics. Simulated both ways.

**Noise** is filtered, not white: gyro 4.6, 6.0, 8.0 mrad/s with a correlation over 2 to 4 ms, 0.26 to 0.63 mrad/s per √Hz below 5 Hz; accelerometer 39 to 49 mm/s², 2.4 mm/s² per √Hz. Bias stability of the gyro 0.02 to 0.03 mrad/s over 100 s: its bias of (−3.2, 1.4, −2.0) mrad/s is a constant for a run. Axes correlate by 0.3 at most.

**Joint velocities have constant offsets:** up to 4.9 mrad/s, 3.1 rms over the joints, while the positions stand still to 0.1 mrad. The same per joint in all three recordings (correlation 0.95 to 0.99). Nothing like it was in the simulation.

**All of this is the robot at rest with motors that were not driven: a lower bound.** A walking robot vibrates.

**The estimator on the recordings** (`g1_estimator_replay`: same receiver, same 2 ms schedule, same settings as `laptop_v2`):
- 10 min and 1 min at rest, with the soles treated as points at rest: all of 329 746 updates accepted, none gated, no numerical failure; the gyro bias is found to 0.4 mrad/s. Within 30 s the estimated tilt leaves the IMU quaternion it started from and settles 14 mrad away in both directions: the same shift as in the table above, found by the controller's own estimator. The accelerometer bias moves slowly to (0.02, −0.04, −0.13) m/s² and takes 5 to 8 mrad of the tilt with it; without a floor the two cannot be told apart (MATHEMATICS §15). On the ground the flat soles fix the tilt.
- Movements, with no contact: accepted without rejection; the velocity estimate declares itself invalid after 0.25 s, as designed.
- **The contact model is not validated by this.** No recording with the feet on the ground exists.

## What has to happen before any command
*(Written on 2026-12-16 afternoon. Items 1 and 2 are done, D-071; the state is in `docs/DEPLOYMENT_READINESS.md`.)*
1. **Start condition:** count ticks that advance, not messages (1 052 per s would be refused). Then the acceptance again, with a simulated robot that sends like the real one (every 0.95 ms, tick in ms).
2. **Estimator:** simulation with the measured biases (accelerometer 0.09 and 0.15 m/s², gyro 3 mrad/s) before they are met for real.
3. **The certifier's limits** (owner's decision), with Unitree's motor data if they can be had.
4. **Unitree's procedure for releasing the robot's own controller** (`humanoid` publishes on `rt/lowcmd` all the time), and what its firmware does when commands stop.
5. The launch gate and the support arrangement (`docs/HARDWARE_COMMISSIONING.md`, between stages 1 and 2).

## 2026-12-17, 15:54: joint zeros by hand (`robot_stops_20261217_155628`, 17 recordings)
Owner at the robot, hanging in zero-torque mode, `scripts/joint_stops_session.sh`: each joint moved slowly to its stops and held there. No command was sent; the robot's own controller still publishes on `rt/lowcmd`.

| joint | end towards the model's lower limit | end towards the upper limit | reading |
|---|---|---|---|
| left knee | −0.0864 (model −0.0873) | +2.859 (model +2.880), folded | straight end **0.9 mrad** from the model; folded end probably thigh against calf |
| right knee | −0.0858 | not tried | straight end **1.5 mrad** from the model |
| left ankle pitch | not reachable by hand (−0.70 at most; model −0.873) | +0.5101 to +0.5102 (twice) | 13.4 mrad inside the model's range |
| right ankle pitch | not reachable (−0.76, held 0.3 s) | +0.5107, +0.5134 | 10.2 to 12.9 mrad inside |
| left ankle roll | −0.2633 (model −0.2618) | +0.2832, +0.2872 | 1.5 and 21 to 25 mrad beyond |
| right ankle roll | −0.2845 | +0.2696 | 23 and 8 mrad beyond |

- **Knees:** the straight stop agrees with the model to 1 to 2 mrad, provided the model's −0.0873 is that stop.
- **Ankle roll: the stops are asymmetric by design, mirrored between the legs,** and wider than the model's ±0.2618 by 23 to 31 mrad in all. Under the assumption that the two ankles are mirror images, the sum of their zero offsets (taken with the same sign convention) is +2.5 ± 4 mrad from the two pairs of stops, which tilts the base by about half of that, 1 to 2 mrad. Their difference cannot be seen in stops (a shift of one ankle one way and the other the other way changes no pair); standing on a level floor shows it, as feet that disagree. Yesterday's suspicion of a 15 mrad offset of the left ankle roll was the asymmetry of its stops.
- **Ankle pitch:** one end each, 10 to 13.5 mrad inside the model's range on both sides alike. Two zero errors that happen to agree are less likely than a stop that is a little narrower than the model's; not decided. The other end is out of reach by hand. **Unchecked.**
- **Hips:** stops out of reach by hand; not checked.
- Repeatability of a stop pushed by hand: 0.1 to 4 mrad.

**For the simulation's question (zeros of 10 mrad fell 4 of 20 walks):** knees and the ankle rolls' common offset are well inside the 5 mrad that never fell a simulated walk. Ankle pitch and hips remain open, and so does the difference between the two ankle rolls. The standing session (stage 1b) measures the leg chains as a whole.

## 2026-12-19: the dry run on the robot (D-075; authorized by the owner, run by the owner)
`scripts/dry_run_session.sh enx00e04c771a5d`, binaries of `350ac40`; recordings in `bench_results/robot_dryrun_20261219_144530`
(checksums in its SHA256SUMS). Unitree's controller as it was; nothing released. **Nothing was sent:** the dry run created no
writer; its command log is empty ("sent 0").
- **The mode query works on the robot:** CheckMode answered every time: `ACTIVE: "ai"` (form `"0"`).
- **One other writer on rt/lowcmd:** `humanoid` (process 1694) on the robot itself; **about 1 000 LowCmd messages per second**
  arrive from it (19 903 in 20 s; 9 819 in 10 s while only listening).
- **The stream as before:** 1 052.7 messages per s, 1 000.1 ticks per s, revision 4, PR ankle mode, every motor in mode 1, no
  fault code, longest gap 1.77 ms, temperatures 28 to 37 C, 49.5 V.
- **The robot carried no load on its joints:** all 23 joints still (under 5 mrad), the torque estimates at most 0.21 N m, the
  base tilted +0.025 forward and -0.04 roll; so Unitree's controller reports itself active and writes at 1 kHz also when the
  joints carry nothing (as already seen in zero-torque mode, D-073).
- **Sensor noise at rest:** joint speed noise median 8.3, max 17.2 mrad/s (the simulation's profile `hardware` assumes 40 mrad/s),
  encoder noise below 0.03 mrad; gyro bias (-2.9, 1.8, -1.6) mrad/s; the accelerometer 17 mrad from the quaternion, as on
  2026-12-16.
- **What a release must change before stage 2a:** CheckMode reporting no controller, and the `humanoid` writer gone from
  discovery with no LowCmd arriving. Whether the release removes the writer is still unknown; it is the next physical question,
  and the release is not authorized.

## 2026-12-19, 14:52: the dry run again, the robot in Developer Mode (switched by the owner)
`bench_results/robot_dryrun_20261219_145244`, binaries of `350ac40`. **Nothing was sent** ("sent 0", no writer).
- **The `humanoid` writer is gone from discovery and no LowCmd message arrives** (0 in 10 s of listening and 0 in the dry run).
- **Every motor reports mode 0 (disabled)** instead of 1. The joints stayed still (under 5 mrad), torque estimates at most
  0.35 N m, the base's tilt as before; the stream unchanged (1 052.7 messages per s, revision 4, PR mode, no fault code).
- **CheckMode still answers `ACTIVE: "ai"` (form "0").** The gate therefore refuses ("the robot's motion controller is active"),
  as it must: Developer Mode stops the writer but the motion_switcher service still reports its controller selected. Whether
  that controller can resume writing is unknown. Unitree's own SDK example for this robot (`g1_ankle_swing_example`) asks the mode
  and calls ReleaseMode until the answer is empty before it starts low-level control.

## 2026-12-19, 15:15: the release in Developer Mode, then the dry run READY (run by the owner)
`g1_release_mode --hardware --interface enx00e04c771a5d` (binaries of `d92a72e`), the robot in Developer Mode, hanging in its
support: READY TO RELEASE (no other writer, no LowCmd, 1 000 states per s, CheckMode "ai"); the operator typed the code and
RELEASE; **ReleaseMode, attempt 1: code 0; CheckMode then: code 0, name "", form "0".** No motor command (the tool has no writer).
Then `scripts/dry_run_session.sh`: **DRY RUN, READY**: no other writer, no LowCmd (0 in 10 s of listening), the motion controller
released, every condition of stage 2a's gate holding within 2 s; nothing sent (`bench_results/robot_dryrun_20261219_151525`).
The recording: every motor in mode 0, all joints still, no fault code, 28 to 39 C, 48.7 V, the stream as before (1 052.6 per s).
**So on this robot exclusive low-level control takes Developer Mode (the remote) AND the release through the mode service.**
Back to normal: a reboot (not yet tried; SelectMode's name for the G1 is unknown).
**Joints with the motors off (from the three dry runs of 2026-12-19, 14:45 to 15:16, the robot hanging, motors in mode 0 from
14:52):** no joint moved by more than 2 mrad over the 31 minutes; the hip yaws by less than 0.3 mrad. Hanging near their gravity
equilibrium the joints carried little load: this does not measure their friction (the simulated robot's joints creep instead:
`docs/ROBOT_BUILD.md`, the lab session).

