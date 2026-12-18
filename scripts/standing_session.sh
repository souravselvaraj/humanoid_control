#!/usr/bin/env bash
# Stage 1b (docs/HARDWARE_COMMISSIONING.md): READ-ONLY, the robot standing on a level floor under Unitree's own controller, operated
# by its owner with the remote, secured by the support. Nothing is sent: g1_hw_observe and g1_hw_ownership (without --query-mode)
# only listen. Afterwards the estimator runs on the recording as the controller would (feet flat on a level floor) and compares
# the legs' tilt with the IMU's.
# Usage: scripts/standing_session.sh IFACE      rehearsal against the simulated robot: DOMAIN=77 SHORT=1 scripts/standing_session.sh lo
set -uo pipefail
cd "$(dirname "$0")/.."; IFACE=${1:?name the network interface}; DOMAIN=${DOMAIN:-0}; B=build/release-sdk2/apps; S=60; [ -n "${SHORT:-}" ] && S=4
for x in g1_hw_observe g1_hw_ownership g1_estimator_replay; do [ -x $B/$x ] || { echo "build $x first"; exit 1; }; done
D=bench_results/$([ -n "${SHORT:-}" ] && echo rehearsal || echo robot)_standing_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
git rev-parse HEAD > "$D/commit.txt"; sha256sum $B/g1_hw_observe $B/g1_hw_ownership > "$D/binary.txt"
finish() { (cd "$D" && sha256sum -- * > SHA256SUMS); echo; echo "recordings in $D"; exit "$1"; }
trap 'echo; echo "ended by the operator"; finish 130' INT
ready() { echo; echo "=== $1"; [ -n "${SHORT:-}" ] || read -r -p "Enter when ready (Ctrl-C ends, what is recorded stays) " _; }
ready "1. robot standing still on a level floor under its own controller, support slack but ready; ${S} s"
# Recording the robot's own LowCmd adds a reader to its writer while it balances: only with RECORD_LOWCMD=1 (named in the request).
L=(); [ -n "${RECORD_LOWCMD:-}" ] && L=(--record-lowcmd "$D/lowcmd_still.bin")
$B/g1_hw_ownership --interface "$IFACE" --domain "$DOMAIN" --seconds 5 "${L[@]}" | tee "$D/ownership.txt"
$B/g1_hw_observe --interface "$IFACE" --domain "$DOMAIN" --seconds $S --raw "$D/still.raw" > "$D/still.txt" 2>&1 || { echo "STOP: no usable states"; finish 1; }
grep -E "interval between|faults now" "$D/still.txt" | tail -2
echo; echo "--- the estimator on it, feet flat on a level floor (as the controller would run):"
$B/g1_estimator_replay "$D/still.raw" --deployment humanoid_examples/humanoid_g1/deployment/laptop_v2 --assume standing | tee "$D/estimator_still.txt"
ready "2. (optional) stepping in place under its own controller, if its operator wants; ${S} s (Ctrl-C to skip)"
L=(); [ -n "${RECORD_LOWCMD:-}" ] && L=(--record-lowcmd "$D/lowcmd_stepping.bin")
$B/g1_hw_ownership --interface "$IFACE" --domain "$DOMAIN" --seconds 5 "${L[@]}" > "$D/ownership_stepping.txt"
$B/g1_hw_observe --interface "$IFACE" --domain "$DOMAIN" --seconds $S --raw "$D/stepping.raw" > "$D/stepping.txt" 2>&1
finish 0
