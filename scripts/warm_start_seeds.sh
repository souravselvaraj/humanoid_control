#!/usr/bin/env bash
# Usage: scripts/warm_start_seeds.sh    (about 1 h)
# D-059, criterion 3: the warm arms, called exactly as the cold ones were (bench_results/d60_val/{a,b}_S{1,2}: same binary and configuration)
cd "$(dirname "$0")/.." && source .venv/bin/activate
S=bench_results/d60_frozen; O=bench_results/d59_val; mkdir -p $O; B=$S/g1_mpc_sim
CF="--config $S/config/simulation.conf --wbc-config $S/config/wbc_weighted.conf --mpc-config $S/config/mpc.conf"
r() { name=$1; shift; [ -f $O/$name/done ] && return; python3 -B scripts/robustness_seeds.py $O/$name --bin $B --jobs 6 --estimator ekf "$@" > $O/$name.log 2>&1 && touch $O/$name/done; echo "$(date +%T) $name: $(tail -2 $O/$name.log | tr '\n' ' ' | cut -c1-200)"; }
r check_S1 --axes sensor --seed-offset 100 --seeds 3 --duration 60 --extra "$CF --set mpc.iterations=1"     # must reproduce the recorded cold runs
for it in 1 2; do
  r a_W$it --axes sensor --seed-offset 100 --seeds 100 --duration 60 --extra "$CF --set mpc.iterations=$it --set mpc.qp_warm_start=true"
  r b_W$it --axes sensor --seed-offset 200 --seeds 100 --duration 30 --extra "$CF --set mpc.iterations=$it --set mpc.qp_warm_start=true"
done
