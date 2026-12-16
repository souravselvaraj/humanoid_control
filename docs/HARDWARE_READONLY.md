# First contact with the robot: read-only observation (checklist)

PLAN §13 step 4. **Nobody has done this yet. It needs the owner's explicit authorization, and the owner runs it.** The only program involved is `g1_hw_observe`. It links no motor-command code; nothing in this repository can command the robot over a network interface (the command channel accepts only loopback and refuses the robot's DDS domain, D-067).

**Subscribing is not silent:** DDS discovery announces the laptop on the robot's network. It does not publish `rt/lowcmd`.

## Before
1. Robot supported on the gantry, emergency stop at hand, nobody in its reach. Its own controller in the state Unitree prescribes for moving the limbs by hand (motors without torque).
2. Laptop connected to the robot's network. The address configuration is the owner's; no script here changes a network setting.
3. Rehearse on loopback first:
   ```bash
   uv run --locked cmake --preset release-sdk2 && uv run --locked cmake --build --preset release-sdk2 --target g1_hw_observe g1_dds_plant
   build/release-sdk2/apps/g1_dds_plant --wait 30 &                                    # simulated robot, domain 77, loopback
   build/release-sdk2/apps/g1_hw_observe --interface lo --domain 77 --seconds 10
   ```

## Run
```bash
build/release-sdk2/apps/g1_hw_observe --interface IFACE --seconds 30 --csv bench_results/robot_still.csv      # robot at rest
build/release-sdk2/apps/g1_hw_observe --interface IFACE --seconds 180 --csv bench_results/robot_joints.csv    # joints moved by hand
```

## What to read, and when to stop
| item | expected | if not |
|---|---|---|
| `mode_machine` | 4 (`g1_23dof_rev_1_0`, this project's model) | **Stop.** 1 = the older 23-DoF robot: other torso, waist offset and hip-roll limits. Every result here is for rev_1_0. |
| `mode_pr` | 0 (PR: ankles as pitch and roll) | Stop: the joint map of the ankles does not apply. |
| checksum faults | 0 | The message layout or the firmware's checksum differs from SDK commit 21d0a3b. Nothing else can be trusted. |
| firmware version field | write it down | – |
| messages per second, longest gap | about 500 per s (the examples run at 2 ms; not documented for LowState) | The controller needs one state per 2 ms and gives up after 10 ms. |
| tick rate | write it down (unit undocumented) | – |
| motion on slots 13, 14, 20, 21, 27, 28 | none | Another robot variant. |
| motor fault codes, temperatures | 0; plausible | Note the codes; ask Unitree. |
| `tau_est` at rest, motors without torque | near 0 | Offsets to be identified. |

**Orientation,** robot hanging upright, then tilted a few degrees by hand:
- quaternion (w, x, y, z) close to a pure heading rotation, accelerometer about (0, 0, +9.81), gyro about 0;
- tilted *forward*: positive rotation about y (left), accelerometer x turns negative; tilted to its *left*: negative rotation about x, accelerometer y turns negative;
- turned to its left seen from above: gyro z positive.

**Joints, one at a time.** The name that reacts, the sign and the zero must match (computed from the URDF; "toes", "left" etc. are the robot's own):
| joint (both sides alike) | slots left / right | a positive angle means |
|---|---|---|
| hip pitch | 0 / 6 | leg backward |
| hip roll | 1 / 7 | leg to the robot's left (left leg outward, right leg inward) |
| hip yaw | 2 / 8 | toes to the left |
| knee | 3 / 9 | knee bends (shank backward) |
| ankle pitch | 4 / 10 | toes down |
| ankle roll | 5 / 11 | left edge of the sole up |
| waist yaw | 12 | torso to the left |
| shoulder pitch | 15 / 22 | arm backward |
| shoulder roll | 16 / 23 | arm to the robot's left |
| shoulder yaw | 17 / 24 | forearm (pointing forward) to the left |
| elbow | 18 / 25 | forearm down |
| wrist roll | 19 / 26 | left edge of the hand up |

Zero: all joints at 0 is the straight-legged posture with the forearms pointing forward. A joint that reads more than 0.2 rad outside its URDF range is reported as a fault: wrong model, wrong map or an offset.

## After
Keep both CSV files. Nothing that follows (the launch gate, any command) may start before every row above is answered, and each later step is authorized on its own (PLAN §13).
