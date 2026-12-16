#!/usr/bin/env bash
# The read-only session of docs/HARDWARE_READONLY.md, run by the owner in a terminal. Sends no motor command (g1_hw_observe
# contains no code for one); DDS discovery announces this computer on the network of IFACE.
# Usage: scripts/readonly_session.sh IFACE [STEPS]    STEPS: e.g. 234 to leave out the first; default 1234
#        rehearsal: DOMAIN=77 SHORT=1 scripts/readonly_session.sh lo
set -uo pipefail
cd "$(dirname "$0")/.."; IFACE=${1:?name the network interface, e.g. from: ip -br addr}; STEPS=${2:-1234}; DOMAIN=${DOMAIN:-0}
O=build/release-sdk2/apps/g1_hw_observe; [ -x $O ] || { echo "build it first: docs/HARDWARE_READONLY.md"; exit 1; }
[ -n "$(ip -br -4 addr show dev "$IFACE" 2>/dev/null | awk '{print $3}')" ] || { echo "$IFACE has no IPv4 address (or does not exist)"; exit 1; }
S=60; M=12; G=(--guide); L=600; [ -n "${SHORT:-}" ] && { S=3; M=2; G=(--guide-auto --guide-seconds 0.3); L=3; }
D=bench_results/$([ -n "${SHORT:-}" ] && echo rehearsal || echo robot)_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
git rev-parse HEAD > "$D/commit.txt"; git status --short > "$D/uncommitted.txt"; sha256sum $O > "$D/binary.txt"; scripts/snapshot_env.sh > "$D/environment.txt" 2>/dev/null
ready() { echo; echo "=== $1"; [ -n "${SHORT:-}" ] || read -r -p "Enter when ready (Ctrl-C ends the session, what is recorded stays) " _; }
finish() { (cd "$D" && sha256sum -- * > SHA256SUMS); echo; echo "recordings in $D"; exit "$1"; }
trap 'echo; echo "ended by the operator"; finish 130' INT
record() { $O --interface "$IFACE" --domain "$DOMAIN" --seconds "$1" --raw "$D/$2.raw"; }
if [[ $STEPS == *1* ]]; then
  ready "step 1: robot supported and untouched, $S s"
  record $S still | tee "$D/still.txt"; r=${PIPESTATUS[0]}
else
  record 3 look > "$D/look.txt" 2>&1; r=$?; grep -E "faults now" "$D/look.txt" | tail -1
fi
[ "$r" -eq 0 ] || { echo; echo "STOP: no usable states; the reason is in the fault lines above. Nothing further is run."; finish 1; }
if [[ $STEPS == *2* ]]; then
  for m in "forward|tilt the robot FORWARD (its top towards where it looks)" "left|tilt the robot TO ITS LEFT" "turn_left|TURN the robot to ITS LEFT (counter-clockwise seen from above)"; do
    what=${m%%|*}; n=1
    while :; do
      ready "step 2, ${m#*|}: start right after Enter, at least 5 degrees, hold a moment, back; $M s"
      record $M "${what}_$n" > "$D/${what}_$n.txt" 2>&1; python3 -B scripts/readonly_report.py --expect "$what" "$D/${what}_$n.raw" | tee -a "$D/movements.txt" && [ "${PIPESTATUS[0]}" -eq 0 ] && break
      [ -n "${SHORT:-}" ] && break
      read -r -p "Enter: repeat, n: keep it and go on " a; [ "$a" = n ] && break
      n=$((n + 1))
    done
  done
fi
if [[ $STEPS == *3* ]]; then
  ready "step 3: the 23 joints by hand, motors without torque"
  $O --interface "$IFACE" --domain "$DOMAIN" "${G[@]}" --raw "$D/guide.raw" | tee "$D/guide.txt"
fi
if [[ $STEPS == *4* ]]; then
  ready "step 4: untouched again, $L s"
  record $L long | tee "$D/long.txt"
fi
finish 0
