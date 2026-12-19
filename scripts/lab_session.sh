#!/usr/bin/env bash
# THE LAB SESSION of 2026-12-20: from the release to this controller standing in the support (docs/HARDWARE_COMMISSIONING.md;
# D-073 to D-075). Run by the owner, step by step, never by Claude. Every step waits for Enter ("s" skips it, "q" ends the
# session); every program has its own launch gate and asks for its own typed confirmation; Ctrl-C ends the running program.
# THE ROBOT HANGS IN ITS SUPPORT THE WHOLE TIME. Emergency stop tested and in the stop holder's hand; operator, stop holder and
# support person present; nobody within reach of a commanded limb.
#   0. dry run (the state as found)
#   1. Developer Mode on the remote (the operator), then g1_release_mode, then the dry run: must be READY
#   2. stage 2a: damping only, feet free, 30 s; then 20 s recorded without commands (what the motors do when commands stop)
#   3. stage 2b: single joints (left knee, left ankle pitch, left hip pitch; left shoulder pitch and wrist roll: steps), each with
#      a state recording beside it
#   4. stage 3: the posture stage, feet free, held 20 s
#   5a. stage 4 in the shadow only: posture stage, lower the support until the terminal shows the feet carrying 50 to 90 % of
#      the weight, GROUND, wait for READY FOR HANDOVER, NO handover; raise the support until the feet are free, Ctrl-C. Recorded
#      beside it; Claude replays the time the feet stood (the legs' tilt against the IMU, stage 1b's check) before 5b
#   5b. stage 4: the same, then HANDOVER; the support then NEARLY TAUT (lowered only until it just carries nothing), never raised
#      while the controller runs; every end is damping: the robot sinks into the support (simulation: by its slack plus the
#      support's own stretch under the weight; tilted up to 0.3 rad)
# Usage: scripts/lab_session.sh IFACE          (2026-12-19: enx00e04c771a5d, 192.168.123.222)
#        REHEARSAL=1 scripts/lab_session.sh lo against build/robot/apps/g1_dds_plant (hanging, a simulated mode service), started beforehand
set -uo pipefail
cd "$(dirname "$0")/.."; IFACE=${1:?name the network interface}
B=build/release-sdk2/apps; RB=build/robot/apps; DEP=humanoid_examples/humanoid_g1/deployment/laptop_v3
C2A=humanoid_examples/humanoid_g1/config/stage2a_damping.conf; CP=humanoid_examples/humanoid_g1/config/posture.conf
for x in $B/g1_hw_observe $RB/g1_stage2a_damping $RB/g1_release_mode $RB/g1_posture $RB/g1_dds_control; do [ -x $x ] || { echo "build $x first"; exit 1; }; done
if [ -n "${REHEARSAL:-}" ]; then H=(--rehearsal); DOM=77; else
  H=(--hardware --interface "$IFACE"); DOM=0
  ip -4 addr show "$IFACE" 2>/dev/null | grep -q "inet 192\.168\.123\." || { echo "STOP: $IFACE is not up with an address in 192.168.123.0/24 (the robot's network)"; exit 1; }
fi
[ -t 0 ] || { echo "STOP: run this in a terminal"; exit 1; }
# The programs must be the ones tested (a rebuild after the tests would run untested code on the robot).
grep -v '^#' scripts/lab_session_binaries.sha256 | sha256sum -c --quiet - || { echo "STOP: a program differs from the tested one (scripts/lab_session_binaries.sha256)"; exit 1; }
D=bench_results/$([ -n "${REHEARSAL:-}" ] && echo rehearsal || echo robot)_session_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
git rev-parse HEAD > "$D/commit.txt"; sha256sum $B/g1_hw_observe $RB/* $C2A $CP $DEP/* 2>/dev/null > "$D/binaries.txt"
sed 's/^\[posture\]$/[posture]\nhold_s = 20/' $CP > "$D/posture_stage3.conf"  # stage 3: a 20 s hold
finish() { (cd "$D" && sha256sum -- * > SHA256SUMS 2>/dev/null); echo; echo "everything is in $D"; exit 0; }
INTERRUPTED=0  # set by a Ctrl-C; a prompt answered after one is asked again (bash's read resumes after the trap)
trap 'INTERRUPTED=1; echo; echo "(Ctrl-C: a running program ends; the session goes on with the next question)"' INT
step() {  # step NAME DESCRIPTION: returns 0 to run, 1 to skip; q ends the session. Only an empty line runs it, and only if no
          # Ctrl-C came while the question was open: after one, or after any other answer, it is asked again.
  echo; echo "================ $1"; echo "$2"
  local a ok
  while true; do
    INTERRUPTED=0
    read -r -p "Enter runs it, s skips it, q ends the session: " a; ok=$?
    if [ $ok -ne 0 ] || [ $INTERRUPTED -ne 0 ]; then echo "(interrupted: nothing started; asked again)"; continue; fi
    case "$a" in "") return 0 ;; s) return 1 ;; q) finish ;; *) echo "(Enter, s or q)" ;; esac
  done
}
dryrun() { $RB/g1_stage2a_damping --config "$C2A" "${H[@]}" --dry-run --log "$D/$1" < /dev/null > "$D/$1.txt" 2>&1; local c=$?; grep -E "^\[dry run" "$D/$1.txt" | tail -1 | cut -c1-230; tail -2 "$D/$1.txt"; return $c; }

step "0. dry run" "As found: listens and asks the mode; nothing is sent." && dryrun dryrun_found
if step "1. release" "Robot hanging in its support, feet free. FIRST switch to Developer Mode on the remote. Then g1_release_mode (code, RELEASE), then the dry run."; then
  $RB/g1_release_mode "${H[@]}" 2>&1 | tee -i "$D/release.txt"
  dryrun dryrun_released || echo "NOT READY: do not go on before the dry run is READY"
fi
if step "2. stage 2a: damping only, 30 s" "Feet free. Type the code, then DAMPING ONLY. Afterwards 20 s are recorded without commands."; then
  $RB/g1_stage2a_damping --config "$C2A" "${H[@]}" --log "$D/stage2a" 2>&1 | tee -i "$D/stage2a.txt"
  echo "--- 20 s without commands, recorded"; $B/g1_hw_observe --interface "$IFACE" --domain $DOM --seconds 20 --raw "$D/stage2a_after.raw" > "$D/stage2a_after.txt" 2>&1
  grep -E "interval between|faults now" "$D/stage2a_after.txt" | tail -2
fi
# The arm joints: the posture stage holds them at low gain (wrist roll kp 10, shoulder pitch 30); the step test (kp 10, 0.05 rad)
# shows whether friction keeps them away from a target (stage 3's settle needs every joint within 0.08 rad).
for jt in "left_knee_joint pulse" "left_knee_joint step" "left_ankle_pitch_joint pulse" "left_ankle_pitch_joint step" "left_hip_pitch_joint pulse" \
          "left_shoulder_pitch_joint step" "left_wrist_roll_joint step"; do
  set -- $jt
  if step "3. stage 2b: $1, $2" "One joint, every other one damped. Type the code, then $1."; then
    $B/g1_hw_observe --interface "$IFACE" --domain $DOM --seconds 60 --raw "$D/2b_${1}_$2.raw" > "$D/2b_${1}_$2.observe.txt" 2>&1 &
    obs=$!; sleep 1
    $RB/g1_posture --deployment $DEP --config $CP --joint "$1" --test "$2" "${H[@]}" --log "$D/2b_${1}_$2" 2>&1 | tee -i "$D/2b_${1}_$2.txt"
    wait $obs
  fi
done
if step "4. stage 3: posture, feet free, 20 s hold" "The joints go to the standing posture at low gain. Type the code, then POSTURE."; then
  $RB/g1_posture --deployment $DEP --config "$D/posture_stage3.conf" --posture "${H[@]}" --log "$D/stage3" 2>&1 | tee -i "$D/stage3.txt"
fi
if step "5a. stage 4 IN THE SHADOW ONLY: no HANDOVER (at most 120 s)" "Type the code and the deployment's id. POSTURE HELD: lower the support until the feet carry 50 to 90 %, then GROUND. Wait for READY FOR HANDOVER (or 30 s after GROUND); do NOT type HANDOVER. Then RAISE the support until the feet are free (the posture stage still holds the joints) and Ctrl-C."; then
  $B/g1_hw_observe --interface "$IFACE" --domain $DOM --seconds 150 --raw "$D/stage4_shadow.raw" > "$D/stage4_shadow.observe.txt" 2>&1 &
  obs=$!; sleep 1
  scripts/start_controller.sh $RB/g1_dds_control "${H[@]}" --deployment $DEP --supported-start --posture-config $CP --duration 120 --log "$D/stage4_shadow" 2>&1 | tee -i "$D/stage4_shadow.txt"
  echo "(the recording beside it runs to its 150 s: wait)"; wait $obs
  echo; echo "--- the check before 5b (read-only): the legs against the IMU while the feet stood, the shadow controller's plans"
  python3 -B scripts/shadow_check.py "$D/stage4_shadow" "$D/stage4_shadow.raw" "$D/stage4_shadow.txt" 2>&1 | tee -i "$D/stage4_shadow.check.txt"
  echo "BEFORE 5b: Claude reads these records too; 5b only with the owner's go."
fi
if step "5b. stage 4: THIS CONTROLLER, supported start (at most 120 s)" "As 5a, then HANDOVER once READY FOR HANDOVER. Then the support NEARLY TAUT (lowered only until it just carries nothing), NEVER raised while the controller runs. Every end is damping: the robot sinks into the support."; then
  $B/g1_hw_observe --interface "$IFACE" --domain $DOM --seconds 150 --raw "$D/stage4.raw" > "$D/stage4.observe.txt" 2>&1 &
  obs=$!; sleep 1
  scripts/start_controller.sh $RB/g1_dds_control "${H[@]}" --deployment $DEP --supported-start --posture-config $CP --duration 120 --log "$D/stage4" 2>&1 | tee -i "$D/stage4.txt"
  echo "(the recording beside it runs to its 150 s: wait)"; wait $obs
fi
echo; echo "Session over. Back to Unitree's controller: reboot the robot. Take the link down."
finish
