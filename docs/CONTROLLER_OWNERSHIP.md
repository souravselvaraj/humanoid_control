# Who commands the motors: the robot's own controller, developer mode, our programs (2026-12-17, D-073)

Every statement carries its source. **[SDK]** Unitree's SDK2 at the pinned commit 21d0a3b: headers in `/usr/local/include/unitree`,
examples in `example/`. **[rl_lab]** `unitree_rl_lab` 4960b84, Unitree's own deployment code for this robot. **[observed]** our
recordings of this robot (`docs/HARDWARE_FINDINGS.md`). **[community]** third-party guides, not verified. **[unknown]** nobody has
told us; to be asked (`docs/MOTOR_LIMITS.md`, questions to Unitree). Unitree's developer guide (support.unitree.com) could not be
read: its pages are rendered by JavaScript and returned only their title.

## Three different things
| | who sends on `rt/lowcmd` | the joints | source |
|---|---|---|---|
| **Damping / zero-torque mode of the robot's own controller** | the robot's own process `humanoid` (PID 1687, later 1698), all the time | limp, no torque | [observed] on 2026-12-16 and 17: writer and messages present while the robot hung in zero-torque mode |
| **Built-in controller released ("developer" or "debug" mode)** | nobody, as long as nobody else starts | whatever the firmware does without commands | [SDK] `MotionSwitcherClient::ReleaseMode`; "debug mode" by the remote: [community] |
| **Custom low-level control** | one program of ours, alone | as commanded | our stage 2a and later; needs the two rows above settled |

**Zero-torque mode is not "released".** In it the robot's own controller still owns `rt/lowcmd` and keeps writing. Our
controller refuses to arm then, and so does stage 2a; that refusal is the safeguard and is not to be worked around.

## The built-in controller, according to the SDK
- **Query:** `MotionSwitcherClient::CheckMode(form, name)`, service `motion_switcher`, API 1001, version 1.0.0.1. An empty name
  means that no motion control service is active. [SDK: `robot/b2/motion_switcher/motion_switcher_api.hpp`; `example/go2/go2_stand_example.cpp`
  prints "The motion control-related service is deactivated." for an empty name.]
- **Release:** `ReleaseMode()`, API 1003. Unitree's G1 example calls it in a loop: `while (CheckMode(form, name), !name.empty()) {
  if (ReleaseMode()) ...; sleep(5); }` [SDK: `example/g1/low_level/g1_ankle_swing_example.cpp`, lines 186 to 191]. It then
  writes LowCmd at 500 Hz with a writer created after the release.
- **Restore:** `SelectMode(name)`, API 1002, exists. No example uses it, and none documents which name restores the G1's normal
  controller. The Go2 example's table of names ("normal", "ai", "advanced") belongs to the Go2. [SDK; G1 name: unknown]
- **Unitree's deployment code checks for other writers itself:** before starting, `unitree_rl_lab` subscribes to `rt/lowcmd` for
  0.2 s and refuses if a message arrives ("The other process is using the lowcmd channel, please close it first.") [rl_lab:
  `deploy/robots/g1_23dof/main.cpp`]. It also checks `mode_machine` = 4, as we do. Its passive state sends kd = 3 on every joint.

## By the remote [community, unverified]
Third-party guides describe L2 + R2 on the remote, with the robot suspended and in damping, as the way into a debug mode in which
the built-in controller is off, and a reboot as the only way back. Not confirmed by Unitree's documentation we could read. If it
holds, it is the operator's way to release; `ReleaseMode` is the program's.

## Unknown, to be asked or measured
1. What the motors do when `rt/lowcmd` stops after the release: hold, damp, or go limp, and after how long. [unknown] This is the
   one physical test of stage 2 that is reviewed separately before it runs (`docs/HARDWARE_COMMISSIONING.md`).
2. Whether a released controller stops writing at once, and whether anything else on the robot writes on `rt/lowcmd`. Measured,
   not assumed: `g1_hw_ownership`.
3. How the G1's normal controller is selected again, by name or by reboot.
4. Whether `CheckMode` itself has any effect beyond answering. Our client sends only it.

## Our tools
- **`g1_hw_ownership --interface IFACE [--query-mode]`** reports the revision and ankle mode, the writers on `rt/lowcmd` other than
  itself, whether LowCmd messages arrive, and (with `--query-mode`) the motion controller; then the prerequisites of exclusive
  control, each PASS, FAIL or UNKNOWN; unknown is never counted as satisfied. Listening works on any interface. **The query
  transmits a request; it is limited to loopback until its use on the robot is authorized.** The query client registers CheckMode
  alone: the SDK refuses any other call before sending (code 3103), tested against a simulated service that counts every call.
- **Releasing is the operator's action, never automatic.** Since 2026-12-19 one program can release, at the owner's request:
  `g1_release_mode` (D-075; for review; run only by the operator, the robot hanging in its support). It registers CheckMode and
  ReleaseMode only (select and silence are refused by the SDK before sending), contains no motor-command writer, and releases only
  when the robot's controller has already stopped commanding (Developer Mode: no writer, no LowCmd), after the typed code and
  RELEASE; at most 5 attempts as in Unitree's example; it stops if commands or a writer appear. No other program releases or
  selects a controller.
- **A release does not by itself prove exclusive ownership.** Stage 2a requires all three: the controller reported released, no
  other writer known, and no LowCmd message from anybody else. Any of them failing, or unknown, means no command.
- **The robot build's launch gates (D-074, `docs/ROBOT_BUILD.md`)** apply the same three conditions in both programs that may
  command the robot (`g1_stage2a_damping`, `g1_dds_control` with `--hardware`), from the same code (`OwnershipMonitor`,
  `ownershipNotOk`), before their command writer exists: all three holding for 2 s, then the operator's typed confirmation.
  `--dry-run` runs the gate on the robot and stops at READY: the way to ask the robot's mode without anything that could command.
  After the controller has armed, only discovery is watched (another writer disarms it); the mode is not asked again and the
  traffic is not checked, because its own messages cannot be told from another's.
- **Measured on the robot, 2026-12-19 (dry run):** CheckMode answers `"ai"` (form `"0"`) while Unitree's controller runs; its writer is
  `humanoid` on the robot, about 1 000 commands per second. The release should make CheckMode answer an empty name and remove that
  writer; to be seen.
- **Measured on the robot, 2026-12-19, 14:52, in Developer Mode:** the `humanoid` writer gone, no LowCmd, the motors in mode 0, but
  CheckMode still `"ai"`. **Developer Mode alone does not satisfy the gate.** Options: a release-only tool (CheckMode and
  ReleaseMode, behind the launch gate, run by the operator: to be built and reviewed), or Unitree's answer (UNITREE_QUESTIONS.md).
- **Measured on the robot, 2026-12-19, 15:15:** Developer Mode (the remote), then `g1_release_mode` (ReleaseMode, accepted at the first
  attempt): CheckMode answers an empty name, no writer, no LowCmd; stage 2a's dry run READY. This is the procedure before stage 2a.

