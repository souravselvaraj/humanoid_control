#!/usr/bin/env bash
# PLAN M7 push-recovery comparison: the same pelvis push (0.2 s at t = 2.0 s) on WBC-only standing (weighted)
# and on MPC + WBC standing (lockstep, policy delay 20 ms). No stepping in either. Ground truth. Reports
# survival, peak and final CoM deviation from the pre-push CoM, solver failures.
# Usage: [BIN=path] scripts/mpc_push_comparison.sh [out_dir]   (Release build)
set -uo pipefail
cd "$(dirname "$0")/.."
OUT=${1:-bench_results/push_cmp}
mkdir -p "$OUT"
stats() {
  python3 - "$1" <<'PY'
import csv, sys
r = list(csv.DictReader(open(sys.argv[1])))
pre = [x for x in r if 1.9 <= float(x['t']) < 2.0]
c0 = (sum(float(x['com_x']) for x in pre) / len(pre), sum(float(x['com_y']) for x in pre) / len(pre))
dev = [((float(x['com_x']) - c0[0])**2 + (float(x['com_y']) - c0[1])**2)**0.5 for x in r if float(x['t']) >= 2.0]
print('peak CoM deviation %5.1f mm, final %5.1f mm' % (1e3 * max(dev), 1e3 * dev[-1]))
PY
}
for f in "0 40 0" "0 70 0" "0 100 0" "0 150 0" "0 200 0" "50 0 0" "100 0 0" "150 0 0" "-50 0 0" "-100 0 0" "-150 0 0"; do
  set -- $f
  imp=$(python3 -c "print(round(0.2*(($1)**2+($2)**2)**0.5,1))")
  w=$(./build/release/apps/g1_sim --controller wbc --demo stand --wbc-config humanoid_examples/humanoid_g1/config/wbc_weighted.conf \
      --duration 6 --push 2.0 0.2 $1 $2 $3 --csv "$OUT/wbc_$1_$2.csv" 2>&1)
  m=$("${BIN:-./build/release/apps/g1_mpc_sim}" --gait stand --duration 6 --push 2.0 0.2 $1 $2 $3 --csv "$OUT/mpc_$1_$2.csv" 2>&1)
  wf=$(echo "$w" | grep -q FALL && echo "FALLS  " || echo "stands ")
  mf=$(echo "$m" | grep -q FALL && echo "FALLS  " || echo "stands ")
  echo "push ($1, $2) N x 0.2 s = $imp N s | WBC-only: $wf $(stats "$OUT/wbc_$1_$2.csv") $(echo "$w" | grep -oE 'failures [0-9]+' | head -1) | MPC+WBC: $mf $(stats "$OUT/mpc_$1_$2.csv") $(echo "$m" | grep -oE 'rejected [0-9]+' | head -1), wbc $(echo "$m" | grep -oE 'failures [0-9]+' | head -1)"
done
