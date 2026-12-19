#!/usr/bin/env bash
# THE DRY RUN ON THE ROBOT (D-075; authorized by the owner on 2026-12-19; run by the owner, not by Claude). It connects to the
# robot's network, listens, and asks the robot's motion controller for its mode (CheckMode: the query client registers nothing
# else, so it cannot release or select a controller). It creates NO command writer and sends NO motor command.
# Unitree's own controller stays as it is: releasing it is not part of this. With it running, the dry run is EXPECTED TO REFUSE,
# and reports every condition: who writes on rt/lowcmd, whether their commands arrive, what the mode query answers.
# Usage: scripts/dry_run_session.sh IFACE          the robot link (2026-12-17: enx00e04c771a5d, address 192.168.123.222)
#        REHEARSAL=1 scripts/dry_run_session.sh lo against build/robot/apps/g1_dds_plant on domain 77, started beforehand
set -uo pipefail
cd "$(dirname "$0")/.."; IFACE=${1:?name the network interface}
B=build/release-sdk2/apps; RB=build/robot/apps; CONF=humanoid_examples/humanoid_g1/config/stage2a_damping.conf
for x in $B/g1_hw_observe $B/g1_hw_ownership $RB/g1_stage2a_damping; do [ -x $x ] || { echo "build $x first"; exit 1; }; done
if [ -n "${REHEARSAL:-}" ]; then DOMAIN=77; MODE=(--rehearsal); else
  DOMAIN=0; MODE=(--hardware --interface "$IFACE")
  ip -4 addr show "$IFACE" 2>/dev/null | grep -q "inet 192\.168\.123\." || { echo "STOP: $IFACE is not up with an address in 192.168.123.0/24 (the robot's network)"; exit 1; }
fi
D=bench_results/$([ -n "${REHEARSAL:-}" ] && echo rehearsal || echo robot)_dryrun_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
git rev-parse HEAD > "$D/commit.txt"; sha256sum $B/g1_hw_observe $B/g1_hw_ownership $RB/g1_stage2a_damping > "$D/binaries.txt"
finish() { (cd "$D" && sha256sum -- * > SHA256SUMS 2>/dev/null); echo; echo "everything is in $D"; exit "$1"; }
trap 'echo; echo "ended by the operator"; finish 130' INT
echo "=== the robot as it is (its own controller running, as usual); nobody near it needs to do anything. About 45 s."
echo; echo "--- 1. listening, 10 s: who writes on rt/lowcmd, and do commands arrive (sends nothing)"
$B/g1_hw_ownership --interface "$IFACE" --domain "$DOMAIN" --seconds 10 | tee -i "$D/ownership.txt"
echo; echo "--- 2. the state stream, 10 s (sends nothing)"
$B/g1_hw_observe --interface "$IFACE" --domain "$DOMAIN" --seconds 10 --raw "$D/states.raw" > "$D/states.txt" 2>&1 || { echo "STOP: no usable states"; finish 1; }
grep -E "interval between|faults now" "$D/states.txt" | tail -2
echo; echo "--- 3. the dry run (asks the motion controller's mode; no writer, no command); expected: refused, about 20 s"
$RB/g1_stage2a_damping --config "$CONF" "${MODE[@]}" --dry-run --log "$D/dryrun" < /dev/null 2>&1 | tee -i "$D/dryrun.txt"
code=${PIPESTATUS[0]}
echo; case $code in
  0) echo "RESULT: READY (every condition held: no other writer, the motion controller reported released). Nothing was sent." ;;
  1) echo "RESULT: refused, as expected while Unitree's controller runs; the reasons are in the last [dry run] line. Nothing was sent." ;;
  *) echo "RESULT: exit code $code (see $D/dryrun.txt). Nothing was sent." ;;
esac
finish "$code"
