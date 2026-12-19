# Questions to Unitree (ready to send; 2026-12-17)

Robot: G1 EDU, 23 joints, `mode_machine` 4, ankles in PR mode; firmware version as shown in the app (the `version` field of LowState
reads 0.0). Low-level control over `rt/lowcmd` with unitree_sdk2 (commit 21d0a3b), from an external computer over Ethernet.

1. **Commands that stop.** What do the motors do when `rt/lowcmd` messages stop arriving after the built-in controller has been
   released: keep the last command, go to damping, or go limp? After how many milliseconds? What happens with a message whose
   CRC is wrong: ignored, or does it count as missing?
2. **Releasing and restoring the built-in controller on this firmware.** Is `MotionSwitcherClient::ReleaseMode()` the supported way,
   or the remote (L2 + R2, as third-party guides say)? Must the robot hang for it? How is the normal controller restored: by
   `SelectMode` with which name, or only by a reboot? Can anything else on the robot write on `rt/lowcmd` after the release?
3. **Ankle limits.** The URDF in `unitree_ros` gives 35 N m and 30 rad/s for ankle pitch and roll since March 2025; the MJCF and
   `unitree_rl_gym` still give 50 N m and 37 rad/s. Which is valid for this robot, and is it a peak or a continuous limit?
4. **Ankles in PR mode.** Which pairs of pitch and roll torque (and speed) are allowed together? How does the firmware act when motor
   A or B would exceed its limit? Is the geometry of the linkage, or the matrix from motor to joint torques, available?
5. **Knee and other joints.** The URDF gives 139 N m for the knee, the product page 120 N m (G1 EDU), the actuator data in
   `unitree_rl_lab` 111 to 131 N m. Which is the limit, for how long, and what are the continuous torques of all joints? At what
   motor temperature does the firmware reduce torque or shut down?
6. **IMU.** In `rt/lowstate` the quaternion is rotated by about 18 mrad (−16 mrad about x, −8 mrad about y) against the raw gyroscope
   and accelerometer of the same message. Is the quaternion corrected for how the IMU is mounted? Which of the two frames is the
   pelvis frame of the URDF?
7. **Joint velocities.** At rest `motor_state.dq` shows a constant offset per joint of up to 5 mrad/s, the same on two days. Known,
   and may it be subtracted?
8. **Joint zeros.** The ankle roll joints move to about −0.26 and +0.28 rad (mirrored between left and right), beyond the URDF's
   ±0.2618. Is that the mechanism, and how precisely are the joint zeros calibrated at the factory?
9. **Damping.** Which damping gains (kd) does Unitree recommend for a hanging robot whose built-in controller is released?

**Added 2026-12-19 (measured on our robot):** In Developer Mode the `humanoid` process stops writing on rt/lowcmd and every motor
reports mode 0, but `MotionSwitcherClient::CheckMode` still returns name "ai", form "0". (a) Does "ai" mean that a motion controller
can still command the motors in Developer Mode? (b) Is `ReleaseMode()` required (or allowed) in Developer Mode before low-level
control, as in `g1_ankle_swing_example`? (c) After ReleaseMode, how is the normal controller restored on the G1: `SelectMode` with
which name, or a reboot?

