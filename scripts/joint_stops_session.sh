#!/usr/bin/env bash
# Joint zeros by hand, read-only (D-071): each leg joint pushed gently to its stops and held there, the robot hanging limp in
# zero-torque mode. Sends no motor command (g1_hw_observe contains no code for one).
# Usage: scripts/joint_stops_session.sh IFACE        rehearsal: DOMAIN=77 SHORT=1 scripts/joint_stops_session.sh lo
set -uo pipefail
cd "$(dirname "$0")/.."; IFACE=${1:?name the network interface}; DOMAIN=${DOMAIN:-0}; O=build/release-sdk2/apps/g1_hw_observe; S=15; [ -n "${SHORT:-}" ] && S=2
D=bench_results/$([ -n "${SHORT:-}" ] && echo rehearsal || echo robot)_stops_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
git rev-parse HEAD > "$D/commit.txt"; sha256sum $O > "$D/binary.txt"
finish() { (cd "$D" && sha256sum -- * > SHA256SUMS); echo; echo "recordings in $D"; exit "$1"; }
trap 'echo; echo "ended by the operator"; finish 130' INT
cat <<'TXT'
For every joint: after Enter, move it SLOWLY by hand to one end until it stops by itself, without force beyond that, and hold it
there still for 2 seconds. Then the same at the other end, hold 2 s, and let go. Both legs hang free, motors without torque.
Stop at once if a joint resists in an unusual way or the robot leaves zero-torque mode.
TXT
for j in "left_knee|LEFT KNEE: press it straight (only this end; the other is out of reach)" "right_knee|RIGHT KNEE: press it straight (only this end)" \
         "left_ankle_pitch|LEFT ANKLE, toes up and down" "right_ankle_pitch|RIGHT ANKLE, toes up and down" \
         "left_ankle_roll|LEFT ANKLE, sole tilted inward and outward" "right_ankle_roll|RIGHT ANKLE, sole tilted inward and outward"; do
  name=${j%%|*}; n=1
  while :; do
    echo; echo "=== ${j#*|}: $S s"; [ -n "${SHORT:-}" ] || read -r -p "Enter when ready " _
    $O --interface "$IFACE" --domain "$DOMAIN" --seconds $S --raw "$D/${name}_$n.raw" > "$D/${name}_$n.txt" 2>&1 || { echo "STOP: no usable states (see $D/${name}_$n.txt)"; finish 1; }
    python3 -B scripts/readonly_report.py --stops "$name" "$D/${name}_$n.raw" | tee -a "$D/stops.txt"
    [ -n "${SHORT:-}" ] && break
    read -r -p "Enter: next joint, r: repeat this one " a; [ "$a" = r ] || break
    n=$((n + 1))
  done
done
finish 0
