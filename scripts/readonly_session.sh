#!/usr/bin/env bash
# The read-only session of docs/HARDWARE_READONLY.md, run by the owner in a terminal. Sends no motor command (g1_hw_observe
# contains no code for one); DDS discovery announces this computer on the network of IFACE.
# Usage: scripts/readonly_session.sh IFACE        rehearsal: DOMAIN=77 SHORT=1 scripts/readonly_session.sh lo
set -uo pipefail
cd "$(dirname "$0")/.."; IFACE=${1:?name the network interface, e.g. from: ip -br addr}; DOMAIN=${DOMAIN:-0}
O=build/release-sdk2/apps/g1_hw_observe; [ -x $O ] || { echo "build it first: docs/HARDWARE_READONLY.md"; exit 1; }
[ -n "$(ip -br -4 addr show dev "$IFACE" 2>/dev/null | awk '{print $3}')" ] || { echo "$IFACE has no IPv4 address (or does not exist)"; exit 1; }
S=60; G=(--guide); L=600; [ -n "${SHORT:-}" ] && { S=3; G=(--guide-auto --guide-seconds 0.3); L=3; }
D=bench_results/$([ -n "${SHORT:-}" ] && echo rehearsal || echo robot)_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
git rev-parse HEAD > "$D/commit.txt"; git status --short > "$D/uncommitted.txt"; sha256sum $O > "$D/binary.txt"; scripts/snapshot_env.sh > "$D/environment.txt" 2>/dev/null
step() { echo; echo "=== $1"; [ -n "${SHORT:-}" ] || read -r -p "Enter when ready (Ctrl-C ends the session) " _; }
finish() { (cd "$D" && sha256sum -- * > SHA256SUMS); echo; echo "recordings in $D"; exit "$1"; }
step "1 of 4: robot supported and untouched, $S s"
$O --interface "$IFACE" --domain "$DOMAIN" --seconds $S --raw "$D/still.raw" | tee "$D/still.txt"; r=${PIPESTATUS[0]}
[ "$r" -eq 0 ] || { echo; echo "STOP: no usable states; the reason is in the fault lines above. Nothing further is run."; finish 1; }
step "2 of 4: tilt the robot by hand: forward, to its left, then turn it to its left, $S s"
$O --interface "$IFACE" --domain "$DOMAIN" --seconds $S --raw "$D/tilt.raw" --csv "$D/tilt.csv" | tee "$D/tilt.txt"
step "3 of 4: the 23 joints by hand, motors without torque"
$O --interface "$IFACE" --domain "$DOMAIN" "${G[@]}" --raw "$D/guide.raw" | tee "$D/guide.txt"
step "4 of 4: untouched again, $L s"
$O --interface "$IFACE" --domain "$DOMAIN" --seconds $L --raw "$D/long.raw" | tee "$D/long.txt"
finish 0
