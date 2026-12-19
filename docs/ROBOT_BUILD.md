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
| `humanoid_hw_robot_link` (`openRobotNetwork`, `grantRobotLink`) | not compiled | compiled, linked by three programs only |
| `g1_posture` (D-075) | loopback only | also `--hardware --interface IFACE` |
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
- **The controller's acceptance on the robot build's binary (6), 2026-12-18 17:25 to 19:30: FAIL.** `laptop_v2` 128 of 134
  (6 failures), `laptop_v3` 124 of 134 (10), the old robot 7 of 7. Every failure attributed:
  - `every_3rd_missing` 3 + 3: the obsolete scenario, criterion kept (as in every acceptance since D-073).
  - Refused at the start by the memory check (stalls 4.1 to 4.8 %): `walk_10min` of both, one `allocation_churn` of v3. The
    laptop was swapping beside the owner's programs.
  - N7 (commands written but not received, more than 3) and once N4 (an 11.6 ms gap): `cpu_load` 2 + 3, `allocation_churn` 2
    of v3. No page fault in the control or writer thread of any of them; the control thread was preempted 84 to 277 times per
    run against 8 to 20 in the same scenarios of the fourth acceptance (same controller code), and 7 to 15 commands per run were
    lost between the DDS write and the simulated robot's receiving thread against none then. **Cause open:** consistent with
    competition for the CPU (D-070), but the CPU pressure at start was about as in the fourth acceptance (0.5 to 1.6 % against 0.6
    to 0.9 %) and no paired run exists; that the robot build is not the cause is not shown. The test that would tell: `cpu_load`
    interleaved between the fourth acceptance's binary and the robot build's.

## Stages 2b and 3, and the supported start (D-075; the owner's second permission of 2026-12-18)
**Built:** a third program that can command the robot, `g1_posture` (stages 2b and 3), and `g1_dds_control --supported-start`.
Same launch gate, same permissions, the same rule: built and tested on loopback only, for the owner's review; not run on the robot.
- **`g1_posture --deployment DIR --config posture.conf (--posture | --joint NAME --test pulse|step)`**, the robot hanging in its
  support, feet free. The posture stage (`humanoid_hw/posture.hpp`): from the measured posture, the gains rise for 2 s with no
  motion; a quintic reference with one duration for all joints (each within 0.25 rad/s and 0.5 rad/s²) brings every joint to the
  deployment's standing posture, slowed smoothly while a joint lags by more than 0.05 rad; then a hold. PD only, no feedforward.
  Supervised every 2 ms: state age, motor faults, joint speed, tracking error (0.20 rad), the predicted torque per joint, and the
  rate of change of the commanded torque at a fixed state. Every fault: damping for 2 s, then the end. Single-joint tests
  (stage 2b): a torque pulse (0.5 N m, 0.2 s, both signs) or a position step (0.05 rad at kp 10), every other joint damped. The
  gate's typed second line is POSTURE or the joint's name. The certifier is set to this program's bounds plus 25 %.
- **`g1_dds_control --supported-start --posture-config posture.conf`** (stand only): the posture stage above through the
  controller's own writer; GROUND typed once the posture is held and the feet stand on the floor: the controller and its EKF are
  initialized from the measured state (on a helper thread; the control loop does not touch the controller meanwhile) and run in
  the shadow; READY FOR HANDOVER after every readiness condition held for 2 s; HANDOVER typed: the commands pass to the
  controller in 1 s by `blendCommands` (gains and targets blended so that the motor torque is exactly the weighted sum of the
  two commands' torques at every state); a controller or estimator failure during the blend reverts to the posture stage in
  0.2 s. State table: `humanoid_hw/handover.hpp`.
- **Why the handover is inside one process:** with two programs, the controller's gate would refuse while the posture
  program's writer exists, so the motors would go without commands for seconds. On loopback that passes only because the
  simulated robot holds the last command forever; what the real firmware does is unknown.

**The simulated robot, made stricter for this (`g1_dds_plant`, test rig):** a hoist that only pulls and can be lowered during a
run (`simulation.rope`, an assumption); three models of what the motors do when commands stop (`--command-loss
hold|limp|damp MS`); a foreign controller whose commands act (`--foreign-applies`) and can hold a posture; a per-slot witness of
every command and a joint log of the applied torque.

**Evaluation options, not decisions:** silence instead of damping when another writer appears (`--on-conflict silence`:
refused with `--hardware` and `--rehearsal`, and by `DdsRobotIO` with a RobotLink); the hold with the controller's last
feedforward frozen (`safety.hold_feedforward`: a deployment setting, off in `laptop_v2` and `laptop_v3`. **Nothing refuses it**:
a deployment that sets it is a new deployment, to be reviewed and accepted. An earlier version of this file said it was refused
on the robot's path; that was wrong, found by the independent review).

## What the owner must know before using it
1. **On the robot the controller starts only through the supported start** (`--hardware` without `--supported-start` is refused:
   a released robot hangs limp). The handover works only while the feet carry 50 to 90 % of the weight (shown on the terminal,
   estimated from the knees' torques; READY requires it). **Every run ends with damping, in every phase, also while the
   controller stands:** at the end of its duration (warned at 30, 15 and 5 s), at Ctrl-C and at any fault. The support must
   take the robot's weight before the end: a slack support lets the robot fall its slack length. The posture stage's own end
   (`g1_posture`) is also an unramped switch to damping (feet free: at most about 4 N m per joint).
2. **The supervisor's fallback is a joint hold at kp 300, kd 5 N m/rad** (SafetySettings defaults, kept by `laptop_v2` and
   `laptop_v3`). Commissioning stage 3 asks for these gains to be reduced to what stage 2b shows safe. Changing it means a new
   deployment and its own acceptance. Not changed.
3. **When another writer appears during a run, the controller keeps sending damping for about 1 s before it ends** (the
   certifier disarms; the loop ends after 500 ticks of damping; 5 damping messages as the last word). Stage 2a goes silent
   instead. Two writers alternating on the motors is unknown territory. Not changed: a change needs its own acceptance.
4. **The mode query is repeated during the whole run** (D-075, after the review: every 0.5 s in `g1_posture` and
   `g1_dds_control`; active, or no answer for 3 s: damping and the end, exit code 5), and the gate's conditions are checked once
   more just before arming (they were up to 30 s old). During the run, LowCmd traffic is not judged (ours cannot be told from
   another's); other writers are watched by discovery. Whether Unitree's writer disappears on release is unknown: the dry run
   on the robot will show it (if it stays, every gate refuses, as it should).
8. **Known, not changed:** stage 2a prints its two phase messages from its 2 ms loop (a blocked terminal would end it in
   silence, safe, but against the project's rule); the joint test is supervised on speed, every joint's motion, the tested
   joint's torque, the state's age and motor faults, not on the torque's rate.
5. **No torque cap.** `--torque-fraction` is refused with `--deployment` and only lowered the certifier's trip threshold; my
   earlier statement that it caps torques was wrong. The certifier's limits come from the deployment (`certifier.conf`).
6. **The first commands after the confirmation may be lost** until DDS matches the new writer with the robot's reader; for stage
   2a harmless (silence is its safe state); for the controller the start-up takes more than 0.5 s after the writer exists.
7. **What loopback cannot show:** the robot's DDS timing and discovery, whether its own controller's writer disappears on
   release, what the firmware does with our commands and after they stop.

## The order of use (docs/HARDWARE_COMMISSIONING.md)
1. The robot link up; then `--dry-run` of stage 2a on the robot (asks CheckMode; nothing sent): shows the stream, the mode and
   who writes on rt/lowcmd, before and after the operator releases Unitree's controller.
2. Stage 2a, damping only, the robot fully supported, feet free.
3. The separately reviewed command-loss test.
4. Stages 2b and 3: `g1_posture --joint` and `--posture`, the robot hanging, feet free.
5. Stage 4: `g1_dds_control --hardware --supported-start`, in the support (lowered until the feet carry 50 to 90 %, GROUND,
   HANDOVER; then lowered in steps; the weight taken by the support again before the end); stage 5.

## Review checklist (files of this change)
`humanoid_hw/include/humanoid_hw/launch_gate.hpp`, `src/launch_gate.cpp`, `src/robot_link.cpp`,
`include/humanoid_hw/ownership_monitor.hpp`, `src/ownership_monitor.cpp`, `ownership_sim.hpp/.cpp` (moved, unchanged),
`low_cmd_channel.*`, `dds_robot_io.*`, `ownership_dds.*`, `damping_session.cpp` (conditions moved, unchanged),
`apps/g1_stage2a_damping.cpp`, `apps/g1_dds_control.cpp`, the CMake files and `CMakePresets.json`, the tests
`test_launch_gate.cpp`, `test_robot_link.cpp`, and `scripts/stage2a_matrix.py`, `scripts/robot_gate_test.py`.

## Results of D-075 (stages 2b, 3 and the supported start), 2026-12-18
**Lockstep simulation (part C of `docs/POSTURE_HANDOVER_ACCEPTANCE.md`, `bench_results/d75/sequence`):** the whole sequence (limp,
damping, joint tests on the left knee, ankle pitch and elbow, posture, lowering to 0.375 m, GROUND, shadow, HANDOVER, supported
standing, slack) on 20 seeds with the sensor profile `hardware`: **standing at the end in 20 of 20**, no posture or joint-test
fault, no revert; the hoist carried 32 to 33 % at the blend. **H3 (the blend adds no jump): 19 of 20, so part C FAILS by its
criterion:** seed 5106, the blend's largest step 18.3 N m against 16.2 N m of the controller alone, at w = 0.90 (the command 90 %
the controller's); the controller's own per-tick changes reach 13 to 16.5 N m with the measured sensor noise.
**Where the controller can take over** (`bench_results/d75/share_probe*`, 2 seeds per lowering): hoist carrying 73 to 100 %: no
(plans rejected, the supervisor's fallback); 21 to 46 %: standing 4 of 4; lowered further: the posture stage alone cannot balance
the robot. Hence the READY condition on the feet's estimated share (50 to 90 %); the estimate is within about 5 % of the truth
once the support stands still.
**Loopback, final round (binaries of `02a0cda`, `bench_results/d75/robot_bin`), STOPPED by the session's harness at 20:55
because the laptop ran critically low on memory; not restarted (its rule):**
- posture matrix: refusals 6 of 6, runs 43 of 43 pass (the posture hold under each command-loss model, Ctrl-C, the stream lost
  under each loss model and frozen, a motor fault, another writer (damping 48 to 62 ms before its first message arrived),
  Unitree's controller re-enabled (exit 5), the four refusals at the gate); **not run:** `code_only` (2 of 3), `no_terminal`, the
  five joint tests.
- **not run:** the supported start on loopback (21 runs), the controller's gate test, the stage-2a rehearsal matrix (its shared
  monitor changed), the competing-writer and fallback evaluations.
- Smoke runs on the same code (not counted): the supported start normal and with Unitree's controller re-enabled in the shadow
  passed (the handover's largest step 4.4 N m against 7.3 of the controller alone; the hoist slack and the feet carrying 100 %
  at the end); a joint step test passed.
**Checked after the review, lockstep (single runs, `bench_results/d75`):**
- **The end of a stage-4 run is an OPEN BLOCKER.** The procedure says the support takes the weight back before the end. Simulated
  (`end_retension`): with the controller standing and the support raised again, all is well up to about 43 % on the support; at
  about 51 % the estimator's state becomes invalid, the policy stale, the controller fails, the supervisor damps; the largest
  torque change in one tick 98 N m, torques up to 52 N m; the robot ends in the support, tilted 0.14 rad. Ending at the
  duration or by Ctrl-C with the support slack drops the robot by the slack length. Needed: a reverse handover (the controller
  back to the posture stage while the feet still carry 60 to 80 %, then the support takes the weight, then damping in the air);
  not built.
- GROUND typed in the air or at first contact: READY came only after the lowering reached the window; standing at the end (2 of 2).
- The 20 seeds again on the current code (`02a0cda`, the joint test's new checks): 20 of 20 standing, no joint-test fault, H3 fails
  in seed 5106 as before.

**Independent review (a fresh model agent, given the requirements and the code, 2026-12-18):** one blocker (every end is damping,
also while the controller stands: now announced; the procedure's remedy, the support taking the weight back, fails in
simulation (above): **still open**), four important findings (the gate's conditions stale
before the first command and the mode not asked during the run: fixed; the direct `--hardware` start: refused; the fallback's
dropped feedforward and a false statement here about `hold_feedforward`: corrected, the fallback itself open; two writers for
about 1 s: open, evaluated), nine minor ones (fixed: threads joined on exceptions, GROUND never kept, discovery known after 1 s,
exit codes, the joint test's supervision, the start posture after arming, stale documents; known: stage 2a prints in its loop,
the posture stage's end is an unramped switch to damping).

## The release tool (2026-12-19; at the owner's request, for review)
`g1_release_mode` (`apps/g1_release_mode.cpp`, `humanoid_hw/mode_release.hpp`): the robot's motion controller released through its
mode service, as Unitree's own example does, ONLY after Developer Mode has stopped that controller's commands (no writer, no LowCmd
arriving; otherwise refused). CheckMode and ReleaseMode registered, nothing else; each sent exactly as Unitree's client sends it
(an empty parameter: read from the compiled SDK). The same launch gate (robot build, `--hardware --interface`, the address checked
before DDS), the typed code and RELEASE, at most 5 attempts 5 s apart, stops if commands or a writer appear. **No motor-command code
in the program** (`nm`, `bench_results/d75/symbols_release.txt`): the damping sender was moved to its own object file for this, which
also removed it from `g1_hw_ownership`, the read-only diagnostic (it had carried the unused writer code since D-073). Loopback
(`bench_results/d75/release_mode`, `scripts/release_mode_test.py`): 6 of 6 pass (released in Developer Mode with one call; refused
while another controller commands; nothing to do when released; stopped when a writer appeared during the wait; nothing released
after a wrong code and Ctrl-C; refused without an answer); the simulated service counted no select or silence call in any case, and
the tool sent no LowCmd. Not run on the robot.


**Stage-2a rehearsal series on the current program (binaries of `0468b8a`, `bench_results/d75/stage2a_rehearsal_final`), 2026-12-19:
69 pass, 3 notes (the killed program: documented), 3 FAIL, all `program_descheduled_30ms`** (the program frozen 30 ms during
damping). In none was a command sent after the freeze. Run 0: the last command arrived 0.036 ms after the test froze the program
(already on its way; the criterion allows 0). Runs 1 and 2: W5 found two commands 0.85 and 0.97 ms apart, 1.4 s and 2.0 s BEFORE
the freeze: a tick about 1 ms late followed by the next on the loop's fixed grid; identical damping commands. The criteria are
kept; these runs count as failures. **Cause not established** (an earlier version of this note blamed "the laptop at that hour":
unsupported). The three ran consecutively, 15:42:28 to 15:43:42, while nothing of mine ran beside them (my compile and four
simulations had ended at 15:30). The mechanism: a tick more than 1 ms but less than 2 ms late is not a reset (only more than a
period is), so the next tick on the fixed grid follows it by less than 1 ms. That is the loop's design under scheduling jitter
beyond 1 ms. In the previous round (`2715b5b`) the scenario passed 3 of 3. Pending: the scenario alone, repeated, on an idle
laptop.

### The lab session (2026-12-19, for 2026-12-20; `scripts/lab_session.sh`, rehearsal `scripts/lab_session_rehearsal.py`)
One script, run by the owner, one step at a time (Enter, s skips, q ends), every program behind its own gate and typed
confirmation: 0 dry run; 1 Developer Mode (remote), `g1_release_mode`, dry run READY; 2 stage 2a and 20 s recorded without
commands; 3 stage 2b (left knee pulse and step, left ankle pitch pulse and step, left hip pitch pulse), each recorded beside; 4
stage 3 (20 s hold); 5a stage 4 in the shadow only (no HANDOVER; the support raised, Ctrl-C), recorded beside, replayed before 5b;
5b stage 4 with HANDOVER, recorded beside. **Display added for it** (no change to any decision, command or gate): `g1_posture`
prints during the hold, once a second, the joint furthest from the target and whether every joint is within settled_error;
`g1_dds_control --supported-start` prints, once a second from 5 s on until the blend, the furthest joint, the feet's share while
the support is lowered, and after GROUND the readiness condition still missing. Values from the 2 ms loop through atomics
(reductions over Eigen expressions, no allocation); the printing on the existing message threads. Reason: POSTURE HELD (and so the
request for GROUND) needs every joint within 0.08 rad; a low-gain arm joint held off by friction (wrist kp 10: 0.8 N m of
friction is 0.08 rad) would otherwise leave the operator without a word until the run's end.
**Rehearsal on loopback:** steps 0 to 4 against the simulated robot hanging from its hoist (mode service "ai", nobody writing):
every step started, took its typed words and ended as expected; dry run refused as found, RELEASED, dry run READY, stage 2a the
full time, the five joint tests done. **Stage 3 refused to start in both full rehearsals** ("a joint is too far from the standing
posture": both hip yaws at their limits, 2.758 rad): in the simulated robot both hip yaws crept outward, 0.15 rad in the first
90 s, then about 0.7 rad per minute; unpowered joints moved at the same rates with frictionloss 0.3 and 0.6 N m (the left wrist
roll about 0.056 rad/s in both). **Why is open:** either the friction is not effective in this plant, or it is MuJoCo's soft
friction, whose creep below the threshold does not depend on the threshold; a run without friction tells them apart (pending).
**The real robot's joints did not move:** the hip yaws by less than 0.3 mrad from 14:45 to 15:16 on 2026-12-19, motors off
(mode 0) from 14:52 (`bench_results/robot_dryrun_20261219_*`); hanging near their gravity equilibrium they carried little load,
so this says nothing about the size of their friction. The refusal is the gate's check working. Stage 3 from a fresh simulated
robot through the same script (`--only 1.,4.`): RELEASED, READY, the posture held 20 s, every joint settled (the shoulder
pitches furthest, 0.039 rad: kp 30 against about 1.3 N m of arm gravity). **This does not show that the posture settles under
the real robot's static friction:** the arm joints' steps in 2b do (added: left shoulder pitch and left wrist roll, steps at the
joint test's kp 10). A run without friction (20 s, nothing commanded): the hip yaw turned at 0.16 rad/s without friction and
not at all with 0.6 N m, so the friction is effective; the arms move with either because the simulated robot starts them away
from their gravity equilibrium (loads above 0.6 N m). Why the hip yaws drifted later, during stage 2a and the joint tests of the
left leg, both sides alike, is not explained.

**Evening checks, 2026-12-19 (binaries of `4cd37c2`, frozen in `bench_results/d75/robot_bin_lab`):**
- **The supported start's series (`scripts/handover_test.py`, 21 scenarios): 21 of 21 by the documented criteria
  (`docs/POSTURE_HANDOVER_ACCEPTANCE.md` H1 to H6) after two corrections of the judge, both re-judged from the saved runs
  (`handover_lab.first_judge.txt`: 15 of 21; `handover_lab.rejudged.txt`):** (1) the stream lost in the shadow: the simulated
  robot falls silent at 36.0 s, so no publication at or after it exists and the judge found "no onset"; the event's time now
  comes from the plant's publication offset: damping 9.9 to 10.4 ms after it (H6: 14). (2) Another writer in the shadow: the
  simulated robot's own controller acts on the joints at once, so the posture stage's error bound ends the run (exit 2) 13 to
  27 ms before the writer's first command reaches the witness, not discovery (exit 3); H6 (damping within 200 ms, only damping
  after) holds; the test now accepts exit 2 or 3 for it (H6 names no exit code). **The kp 300 hold:** entered in the three
  stream-lost runs for 501 to 1 001 ticks inside the shadow controller, not sent (the posture stage's damping was). After a
  handover the same loss would send it for up to about 2 s before the end (inferred; not in this series).
- **5a on loopback (scenario `shadow_only`, new):** GROUND, READY, no HANDOVER, the hoist raised, Ctrl-C: PASS, damping 1.0 ms
  after the Ctrl-C, the feet 68 % in the shadow and 0 % at the Ctrl-C, no drop. Its first run was judged a failure because the
  marker for the blend matched "READY FOR HANDOVER:" (no blend happened; fixed, rerun). The replay of the recording beside it over
  the time the feet stood (`g1_estimator_replay --assume standing --from 36.05 --until 44.98`): 4 464 ticks accepted, no foot
  gated, the legs' tilt minus the IMU's 0.1 mrad (an ideal simulated robot).
- **Ctrl-C in the session (`scripts/lab_session_rehearsal.py --only 1.,4. --ctrl-c`), 7 of 7:** a Ctrl-C then Enter at a prompt
  asks again and starts nothing (bash's read resumes after the trap: a flag set by the trap makes the prompt ask again); a Ctrl-C
  in stage 3's hold: ENDED written through `tee -i`, the posture log written, the simulated robot's last 5 commands damping. The
  programs ignore SIGPIPE (`g1_release_mode` does not; harmless, it sends no motor command); every `tee` is `tee -i` now.
- **Stage 2a, `program_descheduled_30ms` alone, 5 repeats: 3 pass, 2 fail** (`stage2a_descheduled_rerun`; nothing of mine ran
  beside it; the load average was 1.7 to 2.5 from the owner's programs, not measured further). With the series: 3 of 8 runs of
  this scenario fail. W3 in the rerun: a command received 0.2 ms after the freeze. The freeze is a signal from another process, and
  a command written just before it arrives after it; with an allowance of 0 ms that is a race between two processes. W5: it is
  judged only in this scenario, and on the witness's receive times. Across the 50 saved runs with commands (series and rerun), two
  commands under 1 ms apart at the witness occur in 17 runs of 9 scenarios, as close as 0.03 ms. The program's own send times
  (`stage2a_commands.csv`) show both causes: delivery (in `program_descheduled_30ms_1` of the series every send was at least
  1.33 ms after the last) and the loop (in `every_20th_slot_missing_1` two sends 0.04 ms apart, in `program_descheduled_30ms_2` one
  0.988 ms: a tick late by less than a period is not a reset, so the next tick on the grid follows at once). `g1_posture` has the
  same loop. Identical damping commands so close have no physical effect; the criteria stand as written. Open: the owner's
  decision whether to change the loop (a reset when more than half a period late) and rerun the series, or to run stage 2a as it
  is.
- **Through the session script, on loopback (`lab_session_rehearsal.py --only ...`):** the two arm-joint steps of 2b (left
  shoulder pitch and left wrist roll, steps) done; step 5a confirmed with the deployment's id, Ctrl-C at POSTURE HELD (the
  simulated robot hangs: no GROUND): damping the last command, `stage4_shadow.ticks.csv` and the recording beside it written,
  `scripts/shadow_check.py` ran, 5b's question followed. An earlier attempt sent its Ctrl-C at the step's own text ("POSTURE
  HELD" is in it): the controller refused cleanly ("not started: stopped by the operator (before READY)").
- **`scripts/shadow_check.py` (new):** the check between 5a and 5b from the session's own files (the controller's `ticks.csv`,
  the recording beside it, the transcript): the window is the longest READY stretch; the legs against the IMU (both 0.02 and
  0.05 rad shown: the owner's decision); feet gated; the shadow controller's plans. On the simulated 5a: READY 8.5 s, the IMU
  quaternion minus the legs 0.1 mrad, no foot gated, 953 plans on time, 0 rejected.
- **The gate test (`scripts/robot_gate_test.py`, `gate_lab`) on `robot_bin_lab`: 39 of 40.** Refusals 9 of 9 and nothing reached
  the simulated robot; 10 scenarios x 3: one failure, `walk` 0, refused by the controller's own memory check ("tasks stalled on
  memory during 4.2 % of the last 10 s", at most 2.0 %; about 0.8 GB free, the owner's programs holding most of the 15 GB): the
  check working, the same class as in the robot build's acceptance. Two refusal cases not run (`--skip`): `--hardware --interface
  lo` and `--hardware` without an interface (CLAUDE.md: `--hardware` only with an interface that does not exist).
- **The posture matrix (`scripts/posture_matrix.py`, `posture_lab`) on `robot_bin_lab`: refusals 6 of 6, runs 63 of 63**, including
  the joint tests, `code_only` and `no_terminal`, which had not run before. **By mistake its refusals included `g1_posture
  --hardware --interface lo` and `g1_posture --hardware` without an interface** (`--skip` had been added to the gate test only;
  now to the matrix too): both refused before joining DDS; the robot link was down (no carrier), and lo cannot reach the robot.
- **`scripts/lab_session.sh` refuses to start if a program differs from the tested one** (`scripts/lab_session_binaries.sha256`:
  the release tool the owner ran at 15:15, stage 2a's of the series, `g1_posture` and `g1_dds_control` of `robot_bin_lab`, the
  recorder and the replay). Steps 5a and 5b are not rehearsed through
this script (its simulated robot cannot lower the hoist on cue); the supported start's own series: `scripts/handover_test.py`.

