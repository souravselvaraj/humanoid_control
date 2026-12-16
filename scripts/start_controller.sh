#!/usr/bin/env bash
# Starts a controller on this laptop: no sleep while it runs, not on the two low-power cores (D-070).
# Usage: scripts/start_controller.sh COMMAND [ARGUMENTS]     e.g. build/release-sdk2/apps/g1_dds_control --deployment DIR
# The process started here BECOMES the controller (exec), so every signal sent to it reaches the controller. (Until 2026-12-17
# systemd-inhibit was its parent: that one ignores SIGINT, and "kill -INT" on it did not stop the controller.)
set -uo pipefail
[ $# -ge 1 ] || { sed -n 2,4p "$0"; exit 2; }
# The sleep inhibitor lives beside the controller, in a session of its own, and ends when this process has ended.
setsid systemd-inhibit --what=sleep:idle:handle-lid-switch --who="g1 controller $$" --why="robot controller" tail --pid=$$ -f /dev/null > /dev/null 2>&1 < /dev/null &
for _ in $(seq 40); do
  systemd-inhibit --list --no-legend --no-pager 2> /dev/null | grep -q "g1 controller $$ " && exec taskset -c 0-13 "$@"
  sleep 0.05
done
echo "this laptop cannot be kept awake (systemd-inhibit): not started, because a sleeping laptop stops sending commands"; exit 1
