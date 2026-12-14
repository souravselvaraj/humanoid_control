#!/usr/bin/env bash
# Records the software and machine state of an experiment (unprivileged reads only; changes nothing).
# Usage: scripts/snapshot_env.sh [BUILD_DIR]   (default build/release) > env.txt
# Contents: commit and working-tree state, compiler and build flags, library versions, CPU topology, governor/EPP,
# per-core frequency, thermal zones, per-core thermal-throttle counters, load, memory, power supply, top processes.
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${1:-$ROOT/build/release}"
echo "# snapshot $(date -Iseconds)"
echo "## git"
git -C "$ROOT" rev-parse HEAD
git -C "$ROOT" status --short | head -50
echo "## build ($BUILD)"
grep -E '^(CMAKE_BUILD_TYPE|CMAKE_CXX_COMPILER|CMAKE_CXX_FLAGS|CMAKE_CXX_FLAGS_RELEASE|BUILD_SHARED_LIBS|HC_[A-Z_]+):' "$BUILD/CMakeCache.txt" 2>/dev/null
"$(grep -E '^CMAKE_CXX_COMPILER:' "$BUILD/CMakeCache.txt" 2>/dev/null | cut -d= -f2)" --version 2>/dev/null | head -1
# One compile command of the MPC library (the flags actually used: optimization, definitions, no -march).
grep -m1 -o '\-O[0-3s][^"]*centroidal_mpc.cpp' "$BUILD/build.ninja" 2>/dev/null | head -c 600; echo
grep -m1 -E 'FLAGS = .*-O' "$BUILD/build.ninja" 2>/dev/null | head -c 400; echo
grep -m1 -E 'DEFINES = ' "$BUILD/build.ninja" 2>/dev/null | head -c 400; echo
echo "## libraries"
ls "$BUILD/_deps/mujoco-src/lib/" 2>/dev/null | grep -m1 'libmujoco.so.'
ls "$ROOT/.venv/lib/python3.12/site-packages/" 2>/dev/null | grep -iE '^(libpinocchio|cmeel_eigen|eigen|cmeel_boost)' | head
echo "## kernel"
uname -a
echo "## cpu"
lscpu | grep -E 'Model name|^CPU\(s\)|Thread|Core|Socket|L1d|L2|L3'
lscpu -e=CPU,CORE,MAXMHZ,MINMHZ 2>/dev/null
echo "intel_pstate: $(cat /sys/devices/system/cpu/intel_pstate/status 2>/dev/null) no_turbo $(cat /sys/devices/system/cpu/intel_pstate/no_turbo 2>/dev/null)"
for c in /sys/devices/system/cpu/cpu[0-9]*; do
  n=$(basename "$c")
  printf '%s gov %s epp %s cur_khz %s throttle_count %s throttle_ms %s\n' "$n" \
    "$(cat "$c/cpufreq/scaling_governor" 2>/dev/null)" "$(cat "$c/cpufreq/energy_performance_preference" 2>/dev/null)" \
    "$(cat "$c/cpufreq/scaling_cur_freq" 2>/dev/null)" "$(cat "$c/thermal_throttle/core_throttle_count" 2>/dev/null)" \
    "$(cat "$c/thermal_throttle/core_throttle_total_time_ms" 2>/dev/null)"
done
echo "package throttle count $(cat /sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_count 2>/dev/null) ms $(cat /sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_total_time_ms 2>/dev/null)"
echo "## thermal (milli-degC)"
for z in /sys/class/thermal/thermal_zone*; do printf '%s %s\n' "$(cat "$z/type")" "$(cat "$z/temp")"; done 2>/dev/null
echo "## power"
for p in /sys/class/power_supply/*; do printf '%s online %s status %s\n' "$(basename "$p")" "$(cat "$p/online" 2>/dev/null)" "$(cat "$p/status" 2>/dev/null)"; done
echo "## load and memory"
uptime
free -m | head -2
echo "## top processes"
ps -eo pid,pcpu,pmem,etime,comm --sort=-pcpu | head -8
