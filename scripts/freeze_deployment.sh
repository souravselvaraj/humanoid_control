#!/usr/bin/env bash
# Writes DIR/MANIFEST.sha256 over the deployment's files and the robot model (humanoid_hw/deployment.hpp).
# Usage: scripts/freeze_deployment.sh DIR. A changed configuration is a new deployment: copy the directory under a new name.
set -euo pipefail
cd "$1"
if [ -e MANIFEST.sha256 ]; then
  echo "$1 is already frozen; differences:"; sha256sum --quiet -c MANIFEST.sha256 && echo "none"; exit 1
fi
URDF=$(sed -nE 's/^urdf *= *([^ ]+).*/\1/p' robot.conf)
sha256sum robot.conf wbc.conf mpc.conf certifier.conf "$URDF" > MANIFEST.sha256
echo "frozen: $(sha256sum MANIFEST.sha256 | cut -d' ' -f1)"
