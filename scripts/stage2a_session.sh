#!/usr/bin/env bash
# STAGE 2a ON THE ROBOT: damping only (docs/HARDWARE_COMMISSIONING.md; D-073, D-074). Run by the owner, with the owner's separate
# authorization of stage 2a, never by Claude. The robot hanging fully in its support, feet free; its own controller released
# (Developer Mode on the remote, then build/robot/apps/g1_release_mode); emergency stop tested and in hand; operator, stop holder and
# support person present.
#   1. the dry run: must be READY (nobody else on rt/lowcmd, no LowCmd arriving, the motion controller released); otherwise: stop
#   2. g1_stage2a_damping --hardware (it records every state of its session itself: stage2a.stage2a_states.raw): pure damping (kp 0, tau 0, kd 1, knees 2) for at most 30 s after the operator types the shown
#      code and then DAMPING ONLY; silence on any fault; Ctrl-C ends it
#   3. g1_hw_observe records 20 s more right after its end (what the joints do once commands stop)
# Usage: scripts/stage2a_session.sh IFACE          (2026-12-19: enx00e04c771a5d, 192.168.123.222)
#        REHEARSAL=1 scripts/stage2a_session.sh lo against build/robot/apps/g1_dds_plant (released mode service), started beforehand
set -uo pipefail
cd "$(dirname "$0")/.."; IFACE=${1:?name the network interface}
B=build/release-sdk2/apps; RB=build/robot/apps; CONF=humanoid_examples/humanoid_g1/config/stage2a_damping.conf
for x in $B/g1_hw_observe $RB/g1_stage2a_damping; do [ -x $x ] || { echo "build $x first"; exit 1; }; done
if [ -n "${REHEARSAL:-}" ]; then DOMAIN=77; MODE=(--rehearsal); else
  DOMAIN=0; MODE=(--hardware --interface "$IFACE")
  ip -4 addr show "$IFACE" 2>/dev/null | grep -q "inet 192\.168\.123\." || { echo "STOP: $IFACE is not up with an address in 192.168.123.0/24 (the robot's network)"; exit 1; }
fi
[ -t 0 ] || { echo "STOP: run this in a terminal (the confirmation is typed)"; exit 1; }
D=bench_results/$([ -n "${REHEARSAL:-}" ] && echo rehearsal || echo robot)_stage2a_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
git rev-parse HEAD > "$D/commit.txt"; sha256sum $B/g1_hw_observe $RB/g1_stage2a_damping $CONF > "$D/binaries.txt"
finish() { (cd "$D" && sha256sum -- * > SHA256SUMS 2>/dev/null); echo; echo "everything is in $D"; exit "$1"; }
trap 'echo; echo "ended by the operator"; finish 130' INT
echo "=== 1. the dry run: must be READY (nothing is sent)"
$RB/g1_stage2a_damping --config "$CONF" "${MODE[@]}" --dry-run --log "$D/dryrun" < /dev/null > "$D/dryrun.txt" 2>&1
code=$?; tail -3 "$D/dryrun.txt"
[ $code -eq 0 ] || { echo "STOP: not READY (see $D/dryrun.txt): nothing will be sent"; finish 1; }
echo; echo "=== 2. STAGE 2a: damping only. The robot hanging, feet free, the stop holder ready. Type the code, then DAMPING ONLY."
$RB/g1_stage2a_damping --config "$CONF" "${MODE[@]}" --log "$D/stage2a" 2>&1 | tee -i "$D/stage2a.txt"
code=${PIPESTATUS[0]}
echo; echo "=== 3. after the end: 20 s of recording (what the joints do without commands; nothing is sent)"
$B/g1_hw_observe --interface "$IFACE" --domain "$DOMAIN" --seconds 20 --raw "$D/after.raw" > "$D/after.txt" 2>&1
grep -E "interval between|faults now" "$D/after.txt" | tail -2
case $code in
  0) echo "RESULT: the damping ran its full time and ended in silence." ;;
  1) echo "RESULT: refused before sending anything." ;;
  2) echo "RESULT: ABORTED (a fault ended it in silence): see the ENDED line above." ;;
  130) echo "RESULT: stopped by the operator." ;;
  *) echo "RESULT: exit code $code." ;;
esac
finish "$code"
