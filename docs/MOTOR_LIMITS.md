# Motor limits of the G1 (mode_machine 4): what Unitree publishes, what this controller uses

Compared on 2026-12-16 (D-072). Every figure is read from the file or page named, none is measured by us. **No limit has been raised, and none will be without Unitree's confirmation.**

## The official sources do not agree
| joint, motor¹ | URDF `unitree_rl_gym` 276801e (**this project's model**) | URDF `unitree_ros` 42af079 (today) | MJCF, both repositories | training configuration `unitree_rl_lab` 4960b84 | motor curve, same repository²: peak same / opposite direction; full torque up to; no-load speed | product page |
|---|---|---|---|---|---|---|
| hip pitch, hip yaw, waist yaw: N7520-14.3 | 88 N m, 32 rad/s | 88, 32 | 88 | 88, 32 | 71 / 83.3 N m; 22.6; 35.5 rad/s | – |
| hip roll, **knee**: N7520-22.5 | 139, 20 | 139, 20 | 139 | 139, 20 | 111 / 131 N m; 14.5; 22.7 rad/s | **knee 120 N m (EDU), 90 (G1)** |
| **ankle pitch, ankle roll**: two N5020-16, parallel | **50, 37** | **35, 30** | **50** | 35, 30 (23 DoF); 50, 37 (29 DoF, motion imitation) | one motor: 24.8 / 31.9 N m; 30.9; 40.1 rad/s | – |
| shoulder, elbow, wrist roll: N5020-16 | 25, 37 | 25, 37 | 25 | 25, 37 | 24.8 / 31.9 N m; 30.9; 40.1 rad/s | – |

¹ motor names from `unitree_rl_lab`, `assets/robots/unitree.py`, G1 23 DoF; consistent with the gear ratios {14.3, 22.5} given for mode_machine 4 in `unitree_ros`. ² `unitree_actuators.py`: "peak torque test", torque and speed in the same or in opposite directions.

- **Ankles.** `unitree_ros` changed 50 N m, 37 rad/s to 35 N m, 30 rad/s on 2025-03-27 (commit 5ae4fa5, "update joint limit"), in all its G1 URDFs with these ankles. The MJCF files were not changed, and `unitree_rl_gym`, where this project's model comes from, never took it over. So it is not "URDF 35, MJCF 50" everywhere: in our own pinned pair both say 50. The newer and lower figure is taken as the valid one.
- **Knee.** Three figures: 139 (every URDF and MJCF), 120 (product page, G1 EDU; a footnote there says that it is the largest joint's maximum), 111 to 131 (motor curve). Nothing says which holds for how long. No source gives a continuous torque.
- **Everything else** in the two URDFs is the same: masses, inertias, joint frames, ranges (tested: `RobotModel.UnitreesNewerUrdfDiffersInTheAnkleLimitsOnly`). The lidar's pose differs.
- **Friction and rotor inertia,** also given by `unitree_rl_lab`: static friction 1.6 N m (hip pitch, yaw, waist), 2.4 (hip roll, knee), 0.6 (arms); rotor inertia 0.0102, 0.0251 and 0.0036 kg m². This project assumes 0.01 for all joints and no friction (D-025). Not changed here; a reason to expect torque control without friction compensation to fall short at small motions.

## Ankles: pitch and roll share two motors
In PR mode the firmware turns pitch and roll commands into the two motors A and B of the parallel linkage. Its geometry, and how the firmware limits a pair of commands, are not published.

**What can be said without the geometry.** At a fixed ankle angle the linkage maps motor torques linearly to joint torques, τ = Aᵀ τ_motor. The image of the two motors' ranges is convex and symmetric. If it contains 35 N m on each axis alone, it contains everything between:

|τ_pitch| / 35 + |τ_roll| / 35 ≤ 1.

A pair inside this diamond is feasible whatever the linkage is. A pair outside may be feasible or not: in a symmetric linkage, at full pitch torque both motors are at their limit and nothing is left for roll. The same argument holds for speeds with 30 rad/s. The URDF box (35 and 35 at once) is *not* guaranteed. The controller's model has only the box.

**Position.** In PR mode the reachable (pitch, roll) pairs depend on the linkage too. Unitree publishes the parallel ankle's links
(A, B, rods) only for another robot (the R1's MuJoCo model in `unitree_mujoco` 1eb6642); no G1 file has them. **Observed by hand**
on this robot (`robot_20261216_163818/guide.raw` and `robot_stops_20261217_155628`, about 227 000 samples per ankle):

| pitch [rad] | roll reached, left | roll reached, right |
|---|---|---|
| −0.76 to −0.6 | +0.09 to +0.14 | −0.14 to +0.21 |
| −0.5 to −0.3 | −0.27 to +0.26 | −0.08 to +0.09 |
| −0.2 to +0.1 | −0.27 to +0.30 | −0.29 to +0.28 |
| +0.2 to +0.4 | −0.09 to +0.30 | −0.29 to +0.03 |
| +0.5 | +0.02 | −0.03 to 0.00 |

- The full roll range (about ±0.27, wider than the model's ±0.262) was reached between pitch −0.5 and +0.2 rad. Near the pitch
  ends the hand explored little: narrow columns there are gaps in the data, not proven limits. **An inner bound of the coupling,
  not the coupling.**
- **The controller's ankles in simulation** (20 s each of walking 0.1 m/s, sideways, turning, stepping, profile `hardware`, seed
  2201): pitch −0.56 to −0.04 rad, roll −0.21 to +0.21 rad. For the right ankle at pitch −0.5 to −0.3 the hand reached only roll
  −0.08 to +0.09, so **the controller's range is not covered by the observations there**. Not shown to be unreachable either: the
  hand did not try. To be measured in stage 2b (pitch and roll together) or answered by Unitree (question 2).
- The pitch end of −0.873 rad was not reached by hand on either side (−0.71 and −0.76); the other end stops 10 to 13 mrad short
  of +0.524 on both.

## Simulation limits and confirmed hardware limits are kept apart
| | used where | value | confirmed by the manufacturer |
|---|---|---|---|
| joint torque limits of the model (URDF) | WBC, supervisor, simulated motors | `laptop_v2`: ankles 50; `laptop_v3`: 35; others as the URDF | **none** |
| certifier envelope (`certifier.conf`) | the last check before a command leaves | measured in simulation, at most the URDF | **none** |
| motor torque-speed curves | monitor of motor use only (`apps/actuator_use.hpp`) | `unitree_rl_lab` test data | published by Unitree, not stated as limits for this robot |
| ankle coupling | monitor only | the diamond (guaranteed inner bound) | **none** |
| stage-2a damping | `config/stage2a_damping.conf` | kd 1 (knees 2), cap 3 | Unitree's own example and passive values, **not** a statement for a hanging robot |

**No command limit is raised on the strength of simulation.** `laptop_v3` only lowers one.

## What the controller asks for
Simulated, 80 runs of one minute (walking 0.1 m/s 40; sideways, turning, stepping, standing 10 each), sensor errors as measured on the robot (profile `hardware`), seeds 2101 onwards, paired; torques as applied by the simulated motors (`apps/actuator_use.hpp`, `bench_results/d72`). "Share" is the torque over Unitree's motor curve at the speed of that moment.

| largest over all runs | torque [N m] | speed [rad/s] | share of the published limit |
|---|---|---|---|
| hip pitch | 54 | 2.9 | 0.67 of 71 to 83 |
| hip roll | 58 | 1.4 | 0.50 |
| hip yaw | 40 | 1.1 | 0.55 |
| knee | 77 | 3.6 | 0.59 of 111 to 131; 0.64 of 120 |
| waist yaw | 16 | 2.2 | 0.22 |
| arms | 6 | 0.7 | 0.24 |
| **ankle pitch, `laptop_v2`** (limit 50) | **39.5** | 3.4 | **1.13 of 35:** above it in 22 of 160 ankle records, 59 of 4.8 million samples, for 12 ms at most |
| **ankle pitch, `laptop_v3`** (limit 35) | **35.0** | 3.4 | 1.00 |
| ankle roll | 11.5 | 4.6 | 0.33 |
| ankle pair, \|pitch\| + \|roll\| over 35 | – | – | 1.31 (`v2`), 1.29 (`v3`): outside the guaranteed diamond in 0.11 % of the samples, for 24 ms at most |

- **Knee and hips stay below every published figure,** at speeds where the motor curve is flat. Which of the knee's figures is right does not matter for these tasks.
- **Ankles: `laptop_v2` asks for more than Unitree's present limit in normal operation.** Rarely and briefly, but by design: its model allows 50 N m. `laptop_v3` cannot.
- **Neither respects the coupling.** For 0.11 % of the time both ask for pitch and roll together beyond what is guaranteed. Whether the motors can do it is question 2 below. A constraint in the WBC would be a small change (four linear rows per foot); it is not made without the answer, and it would be a change of the validated controller.

**`laptop_v3` against `laptop_v2`, same seeds:** no falls in either; 75 of 80 runs end in exactly the same state; nothing else differs but the certifier's refusals: 2 runs against 1. Both refuse the same sideways run (right knee above 72 N m for 14 ms; D-070 found this rare stop too). `laptop_v3` also refuses one walk, because the right ankle's torque changes by more than 52 N m within 2 ms (1.5 times the limit, and the limit is lower now).

**Pushes while standing** (0.1 s, sensor errors `hardware`, 20 seeds each, seeds 2201 onwards):
| push | falls `v2` / `v3` | refused by the certifier `v2` / `v3` | ankle pitch, largest [N m] |
|---|---|---|---|
| 5 N s forward | 0 / 0 | 0 / 0 | 25 / 25 |
| 10 N s forward | 8 / 7 (one seed differs) | 8 / 8 | 50 / 35 |
| 10 N s backward | 4 / 4 | 20 / 20 | 50 / 35 |
| 10 N s to the left | 0 / 0 | 0 / 0 | 29 / 29 |

No disadvantage of the lower limit was seen; 20 seeds could not show a small one. Pushes of 10 N s forward or backward are beyond what either can be trusted with: known limit, D-067.

## Questions to Unitree
For the G1 EDU with 23 joints, `mode_machine` 4, firmware as shown in the app:
1. Ankle pitch and roll: is 35 N m, 30 rad/s the valid limit (URDF since March 2025), or 50 N m, 37 rad/s? Is it a peak or a continuous value?
2. In PR mode, which combinations of pitch and roll torque are allowed? How does the firmware act when motor A or B would exceed its limit: scale both, or cut one? The geometry of the linkage, or the matrix from motor to joint torques?
3. Knee: 139, 131, 120 or 111 N m? For how long? The continuous torque of every joint, and the temperature at which the firmware reduces it?
4. `rt/lowcmd`: what do the motors do when no message arrives, and after how many milliseconds? What with a wrong checksum?
5. How is the robot's own controller released on this firmware (remote, app, `MotionSwitcherClient::ReleaseMode`), how is it restored, and does the robot have to hang for it?
6. IMU in `rt/lowstate`: the quaternion is rotated by about 1° (−16, −8 mrad about x and y) against the raw gyroscope and accelerometer. Is the quaternion corrected for mounting, and which of the two frames is the pelvis's?
7. `motor_state.dq` has a constant offset of up to 5 mrad/s per joint at rest. Known, and may it be subtracted?
