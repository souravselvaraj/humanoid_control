#!/usr/bin/env bash
# Usage: [SHORT=1] [OUT=name] scripts/latency_block.sh FROZEN_DIR    (FROZEN_DIR: g1_mpc_sim and config/, e.g. bench_results/d66_frozen)
# Controlled MPC latency (D-066, D-059, D-053; about 75 min on an otherwise idle laptop, nothing else running): one process at a time, realtime, control thread on CPU 3, MPC worker on CPU 4,
# helpers on 5 and 2 (pin) or none (ser); profile C references and EKF, sensor axis. SHORT=1: smoke test of every step.
cd "$(dirname "$0")/.."; R=$PWD; S=$R/${1:?frozen directory}; O=$R/bench_results/${OUT:-lat66}; source $R/.venv/bin/activate; mkdir -p $O
P="--set mpc.foothold_input_reference=true --set mpc.track_com=true --set ekf.sole_flat_noise=0.3 --set ekf.accel_noise=0.1"
PIN="--set mpc.threads=3 --set mpc.thread_cpus=5,2"
D1=40; D2=60; D3=900; SEEDS=651,652,653; SEEDS2=651,652; [ -n "$SHORT" ] && { D1=4; D2=4; D3=4; SEEDS=651; SEEDS2=651; }
V=()
for r in 1 2; do for i in euler midpoint analytic hybrid; do
  V+=(--variant "${i}_r${r}_pin=$P $PIN --set mpc.iterations=$r --set mpc.integrator=$i" --variant "${i}_r${r}_ser=$P --set mpc.iterations=$r --set mpc.integrator=$i"); done
  V+=(--variant "warm_r${r}_pin=$P $PIN --set mpc.iterations=$r --set mpc.qp_warm_start=true" --variant "warm_r${r}_ser=$P --set mpc.iterations=$r --set mpc.qp_warm_start=true"); done
H="taskset -c 10 python3 -B $R/scripts/mpc_latency_protocol.py"; C="--realtime --cpu-rt 3 --cpu-mpc 4 --record-cpus 5,2 --bin $S/g1_mpc_sim --config-dir $S/config"
state() { echo "$(date +%T) $1 | $(free -m | awk '/Mem/{print "available",$7} /Swap/{print "swap used",$3}' | paste -sd' ') MB | $(head -1 /proc/pressure/cpu) | $(head -1 /proc/pressure/memory) | $(grep -E 'pswpin|pswpout|pgmajfault' /proc/vmstat | paste -sd' ')"; }
state "integrators and warm start"; $H $O/main $C "${V[@]}" --seeds $SEEDS --duration $D1 --cooldown 3 > $O/main.log 2>&1 || { echo FAILED; tail -3 $O/main.log; }
B1="--set mpc.iterations=1"; B2="$PIN --set mpc.iterations=2"
for s in stand nominal; do state $s; $H $O/$s $C --scenario $s --variant "base_r1_ser=$B1" --variant "base_r2_pin=$B2" --variant "warm_r1_ser=$B1 --set mpc.qp_warm_start=true" --variant "warm_r2_pin=$B2 --set mpc.qp_warm_start=true" --seeds $SEEDS2 --duration $D2 --cooldown 3 > $O/$s.log 2>&1 || { echo FAILED; tail -3 $O/$s.log; }; done
state sustained; $H $O/sustained $C --variant "base_r1_ser=$B1" --seeds 654 --duration $D3 --cooldown 0 > $O/sustained.log 2>&1 || { echo FAILED; tail -3 $O/sustained.log; }
state "latency block finished"
for d in main stand nominal sustained; do echo "== $d"; python3 -B scripts/mpc_latency_summary.py $O/$d --deadline-us 20000; done
