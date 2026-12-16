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
