# The robot build: programs that can command the robot (D-074; FOR THE OWNER'S REVIEW, branch `hw/robot-network-build`)

Built on the owner's written permission of 2026-12-18: "hardware-capable versions of the damping program and of this controller,
each behind a start lock, only for use with the robot in its support, reviewed by the owner before the first run". This file
replaces the stage-2a proposal of 2026-12-17.

**Status: built and tested on loopback only. Nothing here has been run on the robot, and Claude does not run it there.** Each
physical step still needs its own authorization (docs/HARDWARE_COMMISSIONING.md); the order of the stages is unchanged.

## What exists
| | default builds (`dev`, `release`, `release-sdk2`, ...) | robot build (preset `robot`, `build/robot`) |
|---|---|---|
| CMake option `HC_ROBOT_NETWORK` | OFF | ON |
| `humanoid_hw_robot_link` (`openRobotNetwork`, `grantRobotLink`) | not compiled | compiled, linked by two programs only |
| `g1_stage2a_damping` | loopback only, as before | also `--hardware --interface IFACE` |
| `g1_dds_control` | loopback only, as before | also `--hardware --interface IFACE --deployment DIR` |
| every other program (plant, observer, ownership diagnostic, benchmarks) | loopback only | loopback only |

Without an option the robot build's programs behave exactly as the default build's: loopback only. Both also accept
`--rehearsal`: the robot path (gate, confirmation, permission, writer created at confirmation) on loopback against the
simulated robot, which is how it is tested. `--dry-run` runs the gate up to READY and ends: no writer is ever created.

## How the permission works (`humanoid_hw/launch_gate.hpp`)
- **`RobotNetwork`**: made only by `openRobotNetwork`, **before anything joins DDS**: domain 0 on the named interface, which must
  be up and have an IPv4 address in 192.168.123.0/24 (the robot's internal network). Allows only the mode query (CheckMode; the
  query client registers nothing else, so it cannot release or select a controller).
- **`RobotLink`**: made only by `grantRobotLink`, from a `RobotNetwork`, **only if the ownership conditions hold and the operator
  has confirmed**. Allows `LowCmdChannel`, `DdsRobotIO` (which then always refuses conflicts) and `DampingSender`.
- Every transmitting class without a permission keeps `requireSimulationChannel`: "lo" and a domain other than 0.
- The two factories exist only in the robot build: `nm` of the default build's programs shows neither (below). This is a
  boundary for builds and review, not against malice: C++ cannot stop code that is changed. Each factory is called in exactly
  one place per program.
- The simulated motion_switcher and foreign controller are now in their own library (`humanoid_hw_simulated`), linked only by
  the plant and the tests.

## The launch gates
**Both programs, before anything is sent:**
1. Options: `--hardware` needs `--interface` (no default) and takes no `--domain`; stdin must be a terminal (except `--dry-run`).
2. The interface checked (above), before DDS.
3. Observations, as stage 2a made them (`OwnershipMonitor`, shared code): usable states at 900 per s or more, the newest at most
   10 ms old, revision 4 (`rev_1_0`), PR ankle mode, no motor fault, nothing on unused slots; **nobody else on rt/lowcmd** by
   discovery and by traffic; the robot's motion controller **reported released** by CheckMode (no answer counts as not
   released). All of it holding for 2 s, within 20 s.
4. READY, and the operator types a code shown on the terminal, then a second line, within 120 s; the conditions must keep holding.
5. Only then: the permission, and the command writer.

**Stage 2a** (`g1_stage2a_damping --config stage2a_damping.conf --hardware --interface IFACE`): second line `DAMPING ONLY`.
Everything else as validated in D-073 (pure damping, kd at most 3, at most 120 s, silence on any fault). Since D-074 the writer
is created at the confirmation in every mode, so its first commands can be lost until DDS has matched it with the robot's
reader (on loopback: measured below).

**The controller** (`g1_dds_control --hardware --interface IFACE --deployment DIR [task] [--duration S]`): second line the first 8
characters of the deployment's id (shown). In addition to 3: **this controller's start conditions** (standing posture within
0.10 rad per joint, upright within 0.10 rad, joints still, both soles at one height within 2 cm). Refused with `--hardware`:
no `--deployment`; `--config`, `--wbc-config`, `--mpc-config`, `--set`, `--torque-fraction`; `--inject`, `--kill-at`,
`--stall-at`; `--mpc-cpus` (open experiment); `--duration` over 120 s. After the confirmation the existing start-up follows
unchanged (stream, start conditions again, pacing, CPU and memory pressure, arming with nobody else on rt/lowcmd).
**After arming, other writers are watched by discovery only** (10 Hz, as before): the controller's own messages cannot be told
from another's by content, so the traffic check covers the gate, not the run.

**PLAN §13's launch gate, item by item:** `--hardware --i-understand` → `--hardware --interface` and the typed lines;
configuration hash → the deployment's manifest (every file, the URDF included) and its id typed back (stage 2a: its bounds are
compiled in; its configuration file is not hashed); mode_machine → checked; model checksum → in the deployment's manifest;
interactive confirmation → yes, in a terminal.

## Acceptance of the gates (fixed before the runs, 2026-12-18)
On the robot build's binaries, loopback only.
1. **Stage-2a matrix, rehearsal** (`scripts/stage2a_matrix.py OUT --rehearsal --bin-dir build/robot`): the D-073 criteria W1 to W5
   unchanged (docs/STAGE2A_ACCEPTANCE.md), every scenario 3 times, plus `code_without_damping_only` (refused, nothing sent).
2. **Stage-2a matrix, default mode, robot build** (same, without `--rehearsal`): unchanged criteria.
3. **Controller gate** (`scripts/robot_gate_test.py OUT --deployment DIR`), each scenario 3 times, through
   `scripts/start_controller.sh` in a pseudo-terminal, judged from the simulated robot's witness log:
   - G1: no command of ours before the operator's last line; none at all when the gate refuses and in a dry run;
   - G2 (stand, walk 0.1 m/s): commands for at least the run's duration less 1 s, at least 97 % of 500 per s, upright **while the
     controller runs (no fall before its last active command)**, no damping before the end, damping as the last word;
     (amended after one smoke run, before the acceptance runs: the simulated robot keeps running after the controller's
     regular end, and damping on a free-standing robot falls within 0.5 s, D-052; in the smoke run 0.40 s after the end);
   - G3 (another writer appears during the run): no active command later than 200 ms after its first message, damping as
     the last word;
   - G4 (dry run): READY reported, exit 0, nothing sent;
   - refusals: exit 1 within 10 s with the specific reason, nothing received by the simulated robot meanwhile; the default build
     refuses `--rehearsal`.
4. **Symbols:** no default-build program contains `openRobotNetwork` or `grantRobotLink`; in the robot build only
   `g1_stage2a_damping` and `g1_dds_control` do; no program of either build that may command contains the simulated services.
5. **Tests:** `test_launch_gate` (every build), `test_robot_link` (robot build), and the existing hardware tests.
6. **The controller's acceptance on the robot build's binary**, without options (`scripts/hw_sim_matrix.py`, D-071 groups): its
   result reported as it comes, like the fourth acceptance (which FAILED: every_3rd_missing and two refused starts).

## Results
**Symbols (4), 2026-12-18:** default build: `openRobotNetwork`/`grantRobotLink` in none of `g1_stage2a_damping`, `g1_dds_control`,
`g1_dds_plant`, `g1_hw_ownership`, `g1_hw_observe`; robot build: only in `g1_stage2a_damping` and `g1_dds_control` (4 symbols
each); the simulated services only in `g1_dds_plant` in both builds (`bench_results/d74/symbols.txt`). The robot build's
`g1_hw_observe` is byte-identical to the default build's.

**Tests (5):** robot build: `test_robot_link` 4/4, `test_launch_gate` 5/5, `test_stage2a` 6/6, `test_hw_ownership` 3/3,
`test_hw_dds` 4/4, `test_tick_pacer` 14/14, `test_hw_wire` 11/11, `test_hw_deployment` 5/5. Default build: the same minus
`test_robot_link`.

**First round (binaries of `c3b3d23`, `bench_results/d74/*_first`): FAILED, two causes, both fixed:**
- **Stage 2a sent a burst at its start (a regression of D-074):** creating the writer at the confirmation takes about 100 ms on
  loopback, and the 2 ms schedule then caught up: 3 051 commands in 6 s instead of 3 000, about 50 of them less than 1 ms apart.
  Failed W4 (`normal_end`, 3 of 6 runs) and W5 (`program_descheduled_30ms`, 6 of 6). Fix: the schedule restarts after the writer
  exists. Rehearsal 67/75 pass + 3 notes before the fix; default 65/72 + 3 notes.
- **Gate test `competing_publisher` 0/3:** the controller refused correctly every time, but the simulated robot aborted on its way
  out (its simulated foreign controller's thread still running), so nothing confirmed independently that no command arrived. A
  fault of the test rig; fixed. Everything else of the gate test passed (27 runs and 10 refusals).
- One amendment before any acceptance run, after a smoke run: G2 above.

**Second round (binaries of `2715b5b`, `bench_results/d74/`; the controller binary identical to the first round's):**
- **Gate test (3): 41 of 41 pass** (31 runs and 10 refusals). Stand and walk: 6 005 commands over 12.01 s each, the fall 0.40 to
  0.43 s after the regular end (damping, as expected). Every refusal sent nothing. Another writer appearing: the last active
  command 63 to 74 ms before its first message reached the simulated robot (discovery saw it first), then about 460 damping
  commands over 1.1 s (limit 3 above, unchanged).
- **Stage-2a matrix, rehearsal (1): 72 of 72 pass + 3 notes** (the killed program: documented); `normal_end` 3 000 commands in
  5.998 s; the code alone never confirms (3 of 3).
- **Stage-2a matrix, default mode on the robot build (2): 69 of 69 pass + 3 notes.**
- **The controller's acceptance on the robot build's binary (6):** (running)

## What the owner must know before using it
1. **The controller cannot be started from a limp robot.** After the release of Unitree's controller, nothing holds the legs, and
   this controller refuses to start outside the standing posture (by design: only that start has been tested). Holding the
   robot in the posture by hand while it arms is ruled out. Needed: a posture stage (commissioning stage 3: the joints brought
   to the standing posture at low gain in the support, then handed over). **Not built; not covered by the permission.**
2. **The supervisor's fallback is a joint hold at kp 300, kd 5 N m/rad** (SafetySettings defaults, kept by `laptop_v2` and
   `laptop_v3`). Commissioning stage 3 asks for these gains to be reduced to what stage 2b shows safe. Changing it means a new
   deployment and its own acceptance. Not changed.
3. **When another writer appears during a run, the controller keeps sending damping for about 1 s before it ends** (the
   certifier disarms; the loop ends after 500 ticks of damping; 5 damping messages as the last word). Stage 2a goes silent
   instead. Two writers alternating on the motors is unknown territory. Not changed: a change needs its own acceptance.
4. **The mode query is not repeated during the controller's run** (only discovery is). If Unitree's controller is re-activated
   without a new writer appearing, the run does not notice. Whether its writer disappears on release is unknown: the dry run
   on the robot will show it (if it stays, both gates refuse, as they should).
5. **No torque cap.** `--torque-fraction` is refused with `--deployment` and only lowered the certifier's trip threshold; my
   earlier statement that it caps torques was wrong. The certifier's limits come from the deployment (`certifier.conf`).
6. **The first commands after the confirmation may be lost** until DDS matches the new writer with the robot's reader; for stage
   2a harmless (silence is its safe state); for the controller the start-up takes more than 0.5 s after the writer exists.
7. **What loopback cannot show:** the robot's DDS timing and discovery, whether its own controller's writer disappears on
   release, what the firmware does with our commands and after they stop.

## The order of use (docs/HARDWARE_COMMISSIONING.md, unchanged)
1. The robot link up; then `--dry-run` of stage 2a on the robot (asks CheckMode; nothing sent): shows the stream, the mode and
   who writes on rt/lowcmd, before and after the operator releases Unitree's controller.
2. Stage 2a, damping only, the robot fully supported, feet free.
3. The separately reviewed command-loss test.
4. Stages 2b and 3: programs not built (needed first: see 1 above).
5. Stage 4 with this controller, in the support; stage 5.

## Review checklist (files of this change)
`humanoid_hw/include/humanoid_hw/launch_gate.hpp`, `src/launch_gate.cpp`, `src/robot_link.cpp`,
`include/humanoid_hw/ownership_monitor.hpp`, `src/ownership_monitor.cpp`, `ownership_sim.hpp/.cpp` (moved, unchanged),
`low_cmd_channel.*`, `dds_robot_io.*`, `ownership_dds.*`, `damping_session.cpp` (conditions moved, unchanged),
`apps/g1_stage2a_damping.cpp`, `apps/g1_dds_control.cpp`, the CMake files and `CMakePresets.json`, the tests
`test_launch_gate.cpp`, `test_robot_link.cpp`, and `scripts/stage2a_matrix.py`, `scripts/robot_gate_test.py`.
