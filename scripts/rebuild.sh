#! /bin/bash
set -euo pipefail

# Clean debug rebuild — autoc + crrcsim
# Mirrors scripts/rebuild-perf.sh's guards and parallel build (BUILD_JOBS,
# default nproc) so `rm -rf build` cannot clobber a live training run or
# collide with a concurrent rebuild.

REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO"

# --- GUARD 1: a training run is using build/autoc RIGHT NOW ------------------
if pgrep -x autoc >/dev/null 2>&1; then
  echo "rebuild: REFUSING — an autoc training run is active (pid $(pgrep -x autoc | tr '\n' ' '))." >&2
  echo "  This script does 'rm -rf build'. Workers re-exec build/autoc, so a rebuild" >&2
  echo "  mid-run breaks the bake. Wait for it, or set ALLOW_REBUILD_DURING_RUN=1 if" >&2
  echo "  you are certain (e.g. the run is eval-mode and already finished reading)." >&2
  [ "${ALLOW_REBUILD_DURING_RUN:-0}" = "1" ] || exit 1
  echo "rebuild: ALLOW_REBUILD_DURING_RUN=1 set — proceeding anyway." >&2
fi

# --- GUARD 2: another rebuild is already in flight --------------------------
# Shares the lock file with rebuild-perf.sh so concurrent clean rebuilds cannot
# race on `rm -rf build`.
exec 9>"$REPO/.rebuild-perf.lock"
if ! flock -n 9; then
  echo "rebuild: REFUSING — another rebuild holds the lock." >&2
  echo "  Two concurrent 'rm -rf build' runs corrupt each other's tree." >&2
  exit 1
fi

JOBS="${BUILD_JOBS:-$(nproc)}"

set -x
rm -rf build
mkdir build
cd build
cmake -DCMAKE_BUILD_TYPE=Debug ..
make -j"$JOBS"
set +x

# --- GUARD 3: prove the gate actually RAN, don't infer it from $? -----------
cd "$REPO"
EXPECTED="$(grep -c 'add_test(NAME' CMakeLists.txt)"
echo
echo "rebuild: gate self-check — expecting ${EXPECTED} suites to have run."
echo "  (This script's exit status alone is NOT sufficient evidence. If you piped"
echo "   output to a log, count the gtest banners in it -- one per suite -- and"
echo "   check the total equals ${EXPECTED}. The banner text is deliberately NOT"
echo "   quoted here: printing it would inflate the very count you are grepping."
for t in autoc renderer dmp-dump; do
  [ -x "build/$t" ] || { echo "rebuild: FAILED — build/$t missing after a 'successful' build." >&2; exit 1; }
done
echo "rebuild: binaries present (autoc, renderer, dmp-dump). Build OK."
