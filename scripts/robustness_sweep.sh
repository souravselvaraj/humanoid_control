#!/usr/bin/env bash
# M11 robustness subset: plant friction, command delay and sensor noise against the MPC + WBC (controllers
# assume mu = 0.6). One seed (simulation.seed = 1); a single run per cell is a smoke test, not a success rate.
# Usage: scripts/robustness_sweep.sh   (Release build)
set -uo pipefail
cd "$(dirname "$0")/.."
NOISE="--set simulation.noise_q=1e-4 --set simulation.noise_dq=1e-2 --set simulation.noise_gyro=5e-4 --set simulation.noise_accel=1e-2 --set simulation.noise_orientation=1e-3"
run() {
  local label=$1; shift
  r=$(./build/release/apps/g1_mpc_sim "$@" 2>&1)
  echo "$label | $(echo "$r" | grep -oE 'published [0-9]+, rejected [0-9]+' | head -1) | $(echo "$r" | grep -oE 'failures [0-9]+, fallback ticks [0-9]+' | head -1) | $(echo "$r" | grep -oE 'max CoM error [0-9.]+ m|steps [0-9]+|non-foot contact ticks [0-9]+' | tr '\n' ' ') | $(echo "$r" | grep -oE 'safety: mode [a-z]+') | $(echo "$r" | grep -E '^t ' | grep -oE 'base \([^)]*\)|FELL|standing' | tr '\n' ' ')"
}
for mu in 0.4 0.6 1.0; do
  run "friction $mu, walk 0.1, ground truth" --gait walk --vx 0.1 --duration 20 --set simulation.friction=$mu
  run "friction $mu, step in place, ground truth" --gait step --duration 20 --set simulation.friction=$mu
  run "friction $mu, walk 0.1, KF + noise" --gait walk --vx 0.1 --duration 20 --estimator kf --set simulation.friction=$mu $NOISE
done
for d in 0.002 0.004; do
  run "command delay $d s, walk 0.1, ground truth" --gait walk --vx 0.1 --duration 20 --set simulation.command_delay=$d
  run "command delay $d s, walk 0.1, KF + noise" --gait walk --vx 0.1 --duration 20 --estimator kf --set simulation.command_delay=$d $NOISE
done
