#!/usr/bin/env bash
# The checks of docs/DEPLOYMENT_READINESS.md that need their own build. Usage: scripts/checks.sh suite|tsan|asan|ubsan [BUILD_DIR]
#   suite  every test, -O2 with assertions, SDK2 parts included, without debug information (the dev preset's compilers need up
#          to 5.5 GB each with it)
#   tsan   ThreadSanitizer: triple buffer, worker pool, realtime scheduler, DdsRobotIO
#   asan   AddressSanitizer, ubsan: UndefinedBehaviorSanitizer: hardware interface, supervisor, estimator, and since 2026-12-17
#          the MPC (with its plan check) and the WBC (both formulations)
# One compiler at a time, at low priority; stops its own build when less than GUARD_MB of memory are available. Needs
# build/release configured before (its fetched sources are reused). Not beside real-time runs.
# CONFIGURE_ONLY=1: configure and stop (the build can then be run in pieces: cmake --build BUILD_DIR -j 1 --target ...);
# TEST_ONLY=1: skip configuring and building, run the checks on what is built.
set -uo pipefail
cd "$(dirname "$0")/.."; R=$PWD; MODE=${1:?suite, tsan, asan or ubsan}; B=${2:-$R/build/check-$MODE}; GUARD_MB=${GUARD_MB:-900}
[ -d build/release/_deps ] || { echo "configure first: uv run --locked cmake --preset release"; exit 1; }
A=(-DCMAKE_BUILD_TYPE=RelWithDebInfo -DHC_WITH_SDK2=ON -DHC_BUILD_BENCHMARKS=OFF)
for n in BLASFEO GOOGLETEST HPIPM MUJOCO UNITREE_RL_GYM; do A+=("-DFETCHCONTENT_SOURCE_DIR_$n=$R/build/release/_deps/$(echo $n | tr A-Z a-z)-src"); done
CORE="test_mpc test_plan_dynamics test_wbc test_lexicographic"
HW="test_stage2a test_hw_ownership test_tick_pacer test_triple_buffer test_hw_dds test_hw_wire test_hw_deployment test_hw_semantics test_safety_supervisor test_error_state_ekf"
case $MODE in
  suite) F=""; OPT="-O2"; T=all ;;
  tsan) F="-fsanitize=thread"; OPT="-O1 -g1 -fno-omit-frame-pointer"; T="test_triple_buffer test_worker_pool test_realtime test_hw_dds test_hw_ownership"
        A+=("-DCMAKE_CROSSCOMPILING_EMULATOR=setarch;x86_64;-R") ;;
  # Eigen lays out memory differently when compiled with AddressSanitizer, the prebuilt Pinocchio does not: one layout for both.
  asan) F="-fsanitize=address -DEIGEN_MALLOC_ALREADY_ALIGNED=1"; OPT="-O1 -fno-omit-frame-pointer"; T="$HW $CORE" ;;
  ubsan) F="-fsanitize=undefined -fno-sanitize-recover=undefined"; OPT="-O1 -fno-omit-frame-pointer"; T="$HW $CORE" ;;
  *) echo "unknown check $MODE"; exit 1 ;;
esac
[ -n "$F" ] && A+=("-DCMAKE_CXX_FLAGS=$F" "-DCMAKE_EXE_LINKER_FLAGS=${F%% -D*}" "-DCMAKE_SHARED_LINKER_FLAGS=${F%% -D*}")
mkdir -p "$B"
if [ -z "${TEST_ONLY:-}" ]; then
uv run --locked cmake -S "$R" -B "$B" -G Ninja "-DCMAKE_CXX_FLAGS_RELWITHDEBINFO=$OPT" "-DCMAKE_C_FLAGS_RELWITHDEBINFO=-O2" "${A[@]}" > "$B/configure.log" 2>&1 || { tail -5 "$B/configure.log"; exit 1; }
[ -n "${CONFIGURE_ONLY:-}" ] && { echo "configured $B; targets: $T"; exit 0; }
setsid choom -n 950 -- nice -n 10 uv run --locked cmake --build "$B" -j 1 --target $T > "$B/build.log" 2>&1 & P=$!
while kill -0 $P 2>/dev/null; do
  a=$(awk '/^MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  [ "$a" -lt "$GUARD_MB" ] && { echo "only $a MB available, build stopped"; kill -TERM -- -$P; exit 3; }
  sleep 1
done
wait $P || { grep -E "error" -A5 "$B/build.log" | head -20; exit 1; }
echo "built, compiler warnings in our code: $(grep -cE "^$R/.*: warning" "$B/build.log")"
fi
if [ "$MODE" = suite ]; then uv run --locked ctest --test-dir "$B" -j 2 > "$B/test.log" 2>&1; r=$?; grep -E "tests passed|tests failed|Failed" "$B/test.log"; exit $r; fi
export TSAN_OPTIONS="halt_on_error=0 suppressions=$R/tests/tsan_dds.supp" UBSAN_OPTIONS=print_stacktrace=1 ASAN_OPTIONS=detect_leaks=0
bad=0
for t in $T; do
  $([ "$MODE" = tsan ] && echo setarch x86_64 -R) "$B/tests/$t" > "$B/$t.log" 2>&1
  n=$(grep -cE "WARNING: ThreadSanitizer|ERROR: AddressSanitizer|runtime error" "$B/$t.log"); ours=$(grep -E "^    #[0-3] .*hc::" "$B/$t.log" | wc -l)
  echo "$t: $(grep -E '^\[  (PASSED|FAILED)' "$B/$t.log" | head -1), reports $n (with our code in the top frames: $ours)"
  # A failed or unfinished test, or a report of our own. ThreadSanitizer also reports the SDK's own threads (D-067).
  grep -q "^\[  PASSED  \]" "$B/$t.log" && ! grep -q "^\[  FAILED  \]" "$B/$t.log" && [ "$ours" -eq 0 ] && { [ "$n" -eq 0 ] || [ "$MODE" = tsan ]; } || bad=1
done
exit $bad
