#!/usr/bin/env bash
# Push-recovery matrix for the WBC standing controller (ground-truth state). Usage: scripts/wbc_push_matrix.sh [out_dir]
# Each push: pelvis force (fx, fy, fz) [N] for 0.2 s at t = 1 s; reports failures, peak/final CoM deviation, latency.
# Capture-point limits of this stance without stepping (LIP, omega = 3.79 1/s): lateral margin 0.14 m -> about
# 0.53 m/s = 17 N s; forward margin 0.083 m -> about 0.31 m/s = 10 N s (m = 32.1 kg). Pushes bracket them.
set -uo pipefail  # no -e: a fall (exit 1) is a result, not a script error
cd "$(dirname "$0")/.."
OUT=${1:-bench_results/wbc}
mkdir -p "$OUT"
for cfg in wbc wbc_weighted; do
  for f in "0 40 0" "0 70 0" "0 100 0" "30 0 0" "50 0 0" "-50 0 0" "70 0 0"; do
    read -r fx fy fz <<< "$f"
    csv="$OUT/push_${cfg}_${fx}_${fy}.csv"
    summary=$(./build/release/apps/g1_sim --controller wbc --demo stand --wbc-config humanoid_examples/humanoid_g1/config/$cfg.conf \
              --duration 4 --push 1.0 0.2 "$fx" "$fy" "$fz" --csv "$csv" 2>&1 | grep -E "^wbc:|FALL" | tr '\n' ' ')
    stats=$(python3 - "$csv" <<'PY'
import csv, math, sys
r = list(csv.DictReader(open(sys.argv[1])))
dev = [math.hypot(float(x['com_x']) - float(x['com_ref_x']), float(x['com_y']) - float(x['com_ref_y'])) for x in r]
reasons = {}
for x in r:
    if x['ok'] == '0': reasons[x['reason']] = reasons.get(x['reason'], 0) + 1
print('peak CoM deviation %.1f mm, final %.1f mm, max pelvis orientation error %.3f rad (final %.3f), max applied tau/limit %.2f, '
      'non-foot contact ticks %d, failure reasons %s' % (
    1e3 * max(dev), 1e3 * dev[-1], max(float(x['ori_err']) for x in r), float(r[-1]['ori_err']), max(float(x['applied_tau_ratio']) for x in r),
    sum(1 for x in r if int(x['other_contacts']) > 0), reasons or '-'))
PY
)
    echo "$cfg push ($fx, $fy, $fz) N x 0.2 s = $(python3 -c "print(round(0.2*((${fx})**2+(${fy})**2)**0.5,1))") N s | $(echo "$summary" | grep -oE 'FALL[^|]*|failures [0-9]+, fallback ticks [0-9]+') | $stats"
  done
done
