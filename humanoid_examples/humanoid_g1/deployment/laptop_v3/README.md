# laptop_v3: laptop_v2 with the ankle limits Unitree publishes today (candidate; the owner decides)

Only lower limits than `laptop_v2`, nothing raised (D-072):
- `robot.conf`: the URDF of `unitree_ros` (commit 42af079). Ankle pitch and roll 35 N m and 30 rad/s instead of 50 N m and
  37 rad/s; masses, inertias, joint frames and ranges are identical. The WBC, the supervisor and the certifier take these limits.
- `certifier.conf`: ankle pitch 35 N m instead of 50.

The file used until now comes from `unitree_rl_gym`, which never took over Unitree's change of 2025-03-27 ("update joint limit").

Everything else, and everything that is not settled, as in `../laptop_v2/README.md`, except the robot's revision: read on 2026-12-16,
`mode_machine` is 4.
