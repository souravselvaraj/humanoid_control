# Proposal for review: a stage-2a build that may send to the robot (NOT BUILT; 2026-12-17, D-073)

**Nothing in this file exists as code.** Every program in the repository refuses every interface but loopback and the robot's
DDS domain 0. This proposal describes the smallest change that would let **only the damping program** reach the robot, for the
owner to review before anything is written. The locomotion controller (`g1_dds_control`) stays loopback-only in every build.

## What would change
1. **A build option, off by default:** `HC_STAGE2A_ROBOT_NETWORK=OFF`. When off, the code below is not compiled into any binary.
   When on, one additional program is built: `g1_stage2a_damping_robot`. No other program changes.
2. **One channel class, used by one sender:** `RobotDampingChannel`, which accepts DDS domain 0 on exactly the interface named on
   the command line, and can only be constructed by `DampingSender`. `DampingSender` keeps its check: a command is sent only if it
   is pure damping within the configured gains (`dampingFaults() == 0`); anything else is refused and not sent.
3. **The mode query** (`ModeQuery`, CheckMode only; it cannot release or select) allowed on the same interface in this build only.
4. **Launch gate,** all required, none skippable:
   - `--hardware --interface IFACE` given explicitly (no default interface);
   - the robot's revision 4 and PR mode, as now;
   - all prerequisites of `g1_hw_ownership` PASS during the settling time: the controller reported released, no other writer, no
     LowCmd traffic, states at about 1000 per s without fault codes; UNKNOWN is a refusal;
   - the operator types the shown code and, on a second line, `DAMPING ONLY`;
   - stdin is a terminal; the duration is at most 120 s; kd at most 3.
5. **Nothing else.** Same state table (`humanoid_hw/damping_session.hpp`), same silence on every fault, same logs.

## How it would be checked before use
- The diff limited to the files above; reviewed by the owner line by line.
- Tests: the robot channel refuses loopback and any domain but 0; the program refuses without each element of the launch gate
  (driven through a terminal, as in `scripts/stage2a_matrix.py`); the whole stage-2a matrix passes again on loopback with the
  robot build's code paths.
- A build with the option off is shown to contain no `RobotDampingChannel` symbol.

## What it is for, and what it is not
- For stage 2a of `docs/HARDWARE_COMMISSIONING.md` only: the robot fully supported, feet free, its own controller released by its
  operator, three people, the stop holder ready.
- Not for the command-loss test (separately reviewed), not for stage 2b or any motion, not for the locomotion controller.

## Needed from the owner
1. A written yes to building this option, after reading this file.
2. Later and separately: the authorization of each physical step (the mode query on the robot, the release of the robot's own
   controller by its operator, stage 2a itself).
