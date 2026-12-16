# Provenance of the G1 23-DoF model files

| File | Upstream path | SHA-256 |
|---|---|---|
| `g1_23dof_rev_1_0.urdf` | `resources/robots/g1_description/g1_23dof_rev_1_0.urdf` | `cffe6149e0b29abed10b8c6a7e318003676ae4234224044e4af30946599d1ba9` |
| `g1_23dof_rev_1_0.xml` | `resources/robots/g1_description/g1_23dof_rev_1_0.xml` | `8ca62fcccdca91a431ca04f1a42f9c2fda241fdd5e13411168dc82de00f978de` |

- **Upstream:** https://github.com/unitreerobotics/unitree_rl_gym at commit `276801e46c5d433564f24658bac64f254b7d2d4b` (2025-07-25).
- **License:** BSD-3-Clause, Copyright (c) 2016-2023 HangZhou YuShu TECHNOLOGY CO., LTD. ("Unitree Robotics"). The full text is in `LICENSE.unitree`.
- **Modifications:** none. Files are byte-identical to upstream.

## Second source, for limits only
`unitree_ros_42af079/g1_23dof_rev_1_0.urdf`: https://github.com/unitreerobotics/unitree_ros at commit `42af0795621533717003885bdcbe1c88266a1ce4`, path `robots/g1_description/g1_23dof_rev_1_0.urdf`, SHA-256 `7a16cc8fc1cd053ba8ee7b03057585959336c9aee2bad720bb4d2fa980034efb`, unmodified, BSD-3-Clause. It differs from the file above in the limits of the four ankle joints (35 N m, 30 rad/s instead of 50 and 37), the pose of the lidar and the notation of materials; nothing else (D-072; `tests/humanoid_model`).

## Notes
- **Revision.** `rev_1_0` is the revision marked "up-to-date" in the upstream README, and corresponds to `LowState.mode_machine == 4`. The physical robot's revision is **not yet verified**; see `docs/DECISIONS.md`.
- **Meshes.**
  - Not committed (~52 MB).
  - The MJCF has 47 `type="mesh"` geoms. 27 are visual-only (`contype=0 conaffinity=0 density=0`). **20 are collision geoms** (default contype/conaffinity), used for self-collision and for knee, hand and torso contact.
  - Every body has an explicit `<inertial>`, so meshes do not affect mass properties.
  - Simulation must load the meshes. CMake fetches the pinned upstream archive (`276801e`, SHA-256 `545ead52777901578fb645be4eba9dbe51b46dedb67f12545f6fa98f4cbf8d1e`) and sets the MJCF `meshdir` to it at load time. `tests/smoke/test_smoke_mujoco.cpp` pins the 47/20 counts.
- **URDF mesh references.** The URDF also references meshes in `<visual>`/`<collision>`; Pinocchio's kinematic model does not load them.
