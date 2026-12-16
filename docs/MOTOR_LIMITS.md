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

## What the controller asks for
RESULTS_PLACEHOLDER

## Questions to Unitree
For the G1 EDU with 23 joints, `mode_machine` 4, firmware as shown in the app:
1. Ankle pitch and roll: is 35 N m, 30 rad/s the valid limit (URDF since March 2025), or 50 N m, 37 rad/s? Is it a peak or a continuous value?
2. In PR mode, which combinations of pitch and roll torque are allowed? How does the firmware act when motor A or B would exceed its limit: scale both, or cut one? The geometry of the linkage, or the matrix from motor to joint torques?
3. Knee: 139, 131, 120 or 111 N m? For how long? The continuous torque of every joint, and the temperature at which the firmware reduces it?
4. `rt/lowcmd`: what do the motors do when no message arrives, and after how many milliseconds? What with a wrong checksum?
5. How is the robot's own controller released on this firmware (remote, app, `MotionSwitcherClient::ReleaseMode`), how is it restored, and does the robot have to hang for it?
6. IMU in `rt/lowstate`: the quaternion is rotated by about 1° (−16, −8 mrad about x and y) against the raw gyroscope and accelerometer. Is the quaternion corrected for mounting, and which of the two frames is the pelvis's?
7. `motor_state.dq` has a constant offset of up to 5 mrad/s per joint at rest. Known, and may it be subtracted?
