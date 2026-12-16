#!/usr/bin/env bash
# Centroidal MPC + weighted WBC in MuJoCo (lockstep, ground truth, policy delay one MPC period): stand,
# step in place (quasi-static and LIP), walking in every direction, turning, stopping. Usage:
#   [BIN=path] scripts/mpc_walk_matrix.sh [extra g1_mpc_sim args]   (Release build; e.g. --estimator kf)
set -uo pipefail
cd "$(dirname "$0")/.."
EXTRA=("$@")
run() {
  echo "== $* ${EXTRA[*]}"
  "${BIN:-./build/release/apps/g1_mpc_sim}" "$@" "${EXTRA[@]}" 2>&1 | grep -E "^mpc:|^gate|^policy|^estimation|^wbc|^tracking|FELL|^t |^safety|^checkpoints"
}
run --gait stand --duration 15
run --gait step --duration 30 --set gait.lip_reference=false --set gait.com_sway=1 --set gait.t_double=2.5 --set gait.t_swing=0.8 --set gait.unload_time=0.3
run --gait step --duration 20
run --gait walk --vx 0.1 --duration 20
run --gait walk --vx 0.2 --duration 20
run --gait walk --vx -0.05 --duration 20
run --gait walk --vy 0.05 --duration 20
run --gait walk --wz 0.2 --duration 20
run --gait walk --vx 0.1 --wz 0.15 --duration 20
run --gait walk --vx 0.1 --duration 16 --stop-at 10
