# First contact with the robot: read-only observation (checklist)

PLAN §13 step 4. **Nobody has done this yet. It needs the owner's explicit authorization, and the owner runs it.** The only program involved is `g1_hw_observe`. It links no motor-command code; nothing in this repository can command the robot over a network interface (the command channel accepts only loopback and refuses the robot's DDS domain, D-067).

**Subscribing is not silent:** DDS discovery announces the laptop on the robot's network. It does not publish `rt/lowcmd`.

## Before
1. Robot on a support arrangement approved by the lab, emergency stop at hand and its function known to everyone present, nobody in its reach. Its own controller in the state Unitree prescribes for moving the limbs by hand (motors without torque). How to get there is Unitree's procedure, not this project's.
2. Laptop connected to the robot's network. The address configuration is the owner's; no script here changes a network setting. `ip -br addr` shows the interface name (IFACE below); it needs an unused address in the robot's network (192.168.123.0/24 by PLAN §2; its onboard computer is said to be .164). With NetworkManager, use a profile of its own; an address added by `ip addr add` is deleted when the automatic configuration of the same adapter times out after 45 s:
   ```bash
   nmcli connection add type ethernet ifname IFACE con-name g1-robot ipv4.method manual ipv4.addresses 192.168.123.222/24 ipv4.never-default yes ipv6.method disabled connection.autoconnect no
   nmcli connection up g1-robot            # afterwards: nmcli connection down g1-robot
   ```
   An active firewall (`systemctl is-active ufw`) has to let the robot's messages in on that interface, otherwise the tool reports "no message on rt/lowstate".
3. Build and rehearse on loopback. Every line must succeed before the robot is involved:
   ```bash
   cd ~/humanoid_control && git status --short && git log --oneline -1        # clean; write the commit down
   uv run --locked cmake --preset release-sdk2
   uv run --locked cmake --build --preset release-sdk2 -j 1 --target g1_hw_observe g1_dds_plant test_hw_wire test_hw_dds test_hw_semantics
   for t in wire dds semantics; do build/release-sdk2/tests/test_hw_$t | tail -1; done
   build/release-sdk2/apps/g1_dds_plant --wait 200 --show-joints 4 6 > /dev/null &      # simulated robot, domain 77, loopback
   build/release-sdk2/apps/g1_hw_observe --interface lo --domain 77 --guide-auto       # "all 23 react with the model's name and sign"
   ```

## Run
`scripts/readonly_session.sh IFACE` (or with the steps wanted, `… IFACE 234`) asks for the tilts one by one and judges each, and otherwise does all of the following, waits for Enter before each step, and ends after the first one if the states cannot be trusted (rehearsal: `DOMAIN=77 SHORT=1 scripts/readonly_session.sh lo` beside `g1_dds_plant --wait 60`). By hand, one folder per session; `--raw` refuses to overwrite, and everything printed goes to the text files as well:
```bash
D=bench_results/robot_$(date +%Y%m%d_%H%M); mkdir -p $D; O=build/release-sdk2/apps/g1_hw_observe
scripts/snapshot_env.sh > $D/environment.txt; git rev-parse HEAD > $D/commit.txt
$O --interface IFACE --seconds 60  --raw $D/still.raw | tee $D/still.txt      # 1. at rest, hanging upright, untouched
$O --interface IFACE --seconds 60  --raw $D/tilt.raw  | tee $D/tilt.txt       # 2. tilted forward, left, turned left, by hand
$O --interface IFACE --guide       --raw $D/guide.raw | tee $D/guide.txt      # 3. the 23 joints: Enter starts each one, repeat as needed
$O --interface IFACE --seconds 600 --raw $D/long.raw  | tee $D/long.txt       # 4. ten minutes: rates, gaps, clock drift
sha256sum $D/* > $D/SHA256SUMS
```
Any recording can be read again later without the robot: `$O --replay $D/still.raw [--csv FILE]`.

## What to read, and when to stop
| item | expected | if not |
|---|---|---|
| `mode_machine` | 4 (`g1_23dof_rev_1_0`, this project's model) | **Stop.** 1 = the older 23-DoF robot: other torso, waist offset and hip-roll limits. Every result here is for rev_1_0. |
| `mode_pr` | 0 (PR: ankles as pitch and roll) | Stop: the joint map of the ankles does not apply. |
| checksum faults | 0 | The message layout or the firmware's checksum differs from SDK commit 21d0a3b. Nothing else can be trusted. |
| firmware version field | write it down, together with the version the Unitree app shows | – |
| publishers on `rt/lowstate` | exactly 1, the robot | A second one: another program or a simulator on the same network. |
| publishers on `rt/lowcmd` | write down who and how many. While the robot's own controller runs there will be one. | Commanding later requires **none but ours**; the program refuses to arm otherwise. How the robot's own controller is released is Unitree's procedure and a separate, authorized step. |
| messages per second, P99 and longest gap (10 min) | 500 per s or a multiple; no gap over 10 ms (the examples run at 2 ms; the rate of LowState is not documented) | Another rate: the controller refuses to start. Gaps over 10 ms: it would damp. Both are questions to solve before any command. |
| one-way latency | not observable: the two clocks have nothing in common | A round trip needs a command and belongs to a later, authorized step. |
| tick rate | write it down (unit undocumented); steady against the laptop's clock to better than 0.1 % | – |
| motion on slots 13, 14, 20, 21, 27, 28 | none | Another robot variant. |
| motor fault codes, temperatures | 0; plausible | Note the codes; ask Unitree. |
| `tau_est` at rest, motors without torque | near 0 | Offsets to be identified. |

**If the first lines of any run say "robot revision", "ankle mode" or "checksum": stop there.** The guided run then refuses to start; the recordings are still worth keeping.

**Orientation,** robot hanging upright, then tilted a few degrees by hand:
- quaternion (w, x, y, z) close to a pure heading rotation, accelerometer about (0, 0, +9.81), gyro about 0;
- tilted *forward*: positive rotation about y (left), accelerometer x turns negative; tilted to its *left*: negative rotation about x, accelerometer y turns negative;
- turned to its left seen from above: gyro z positive.

**Joints, one at a time** (run 3 judges name, sign and whether `dq` agrees with the change of `q`). Expected, computed from the URDF; "toes", "left" etc. are the robot's own:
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
Keep the folder. The results decide what is allowed next (`docs/HARDWARE_COMMISSIONING.md`, stage 1). **Nothing that commands the robot may start before every row above is answered and the owner has authorized that step.** Reading tells nothing about what the firmware does with a bad checksum, or when commands stop, or how strong and how fast the motors are.
