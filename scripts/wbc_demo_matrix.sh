#!/usr/bin/env bash
# All WBC demonstrations in both modes (MuJoCo plant). Usage: scripts/wbc_demo_matrix.sh [out_dir [extra g1_sim args]]
#   e.g. scripts/wbc_demo_matrix.sh bench_results/wbc_kf --estimator kf   (estimated state instead of ground truth)
# Reports per run: falls, WBC failures and fallback ticks, real touchdowns, non-foot plant contacts (self-collision,
# knee/hand/torso on the floor), max CoM tracking error, max pelvis orientation error, max applied torque ratio and
# WBC latency. A run "passes" only with no fall, the expected touchdowns and zero non-foot contact ticks.
set -uo pipefail
cd "$(dirname "$0")/.."
OUT=${1:-bench_results/wbc}
shift || true
EXTRA=("$@")
mkdir -p "$OUT"
for cfg in wbc wbc_weighted; do
  for d in stand squat shift_x shift_y arms single_leg step; do
    case $d in stand) dur=5;; single_leg) dur=14;; step) dur=30;; *) dur=10;; esac
    csv="$OUT/demo_${cfg}_${d}.csv"
    summary=$(./build/release/apps/g1_sim --controller wbc --demo "$d" --wbc-config humanoid_examples/humanoid_g1/config/$cfg.conf \
              --duration "$dur" --csv "$csv" "${EXTRA[@]}" 2>&1 | grep -E "^wbc:|FALL|^estimation" | tr '\n' ' ')
    stats=$(python3 - "$csv" <<'PY'
import csv, sys
r = list(csv.DictReader(open(sys.argv[1])))
td = sum(1 for i in range(1, len(r)) if r[i - 1]['phase'] == 'touchdown' and r[i]['phase'] != 'touchdown')
print('touchdowns %d, non-foot contact ticks %d, max pelvis error %.3f rad' % (
    td, sum(1 for x in r if int(x['other_contacts']) > 0), max(float(x['ori_err']) for x in r)))
PY
)
    echo "$cfg $d ${dur}s | $(echo "$summary" | grep -oE 'FALL[^|]*|failures [0-9]+, fallback ticks [0-9]+|max CoM tracking error [0-9.]+ m|max applied \|tau\|/effort [0-9.]+|latency median [0-9]+ us, P95 [0-9]+, P99 [0-9]+, max [0-9]+|drift max xy [0-9.]+ m, z [0-9.]+ m|RMS [0-9.]+ m/s' | tr '\n' ';') $stats"
  done
done
