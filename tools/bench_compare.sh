#!/bin/sh
# Compare the current code with the pre-refactor renderer (commit d11ce94) on the host:
#   1. pixel equality over a frame sequence (single worker: both are deterministic)
#   2. per-stage time, REPS alternating runs of FRAMES frames, pinned to one CPU when taskset exists
#
#   tools/bench_compare.sh [FRAMES] [REPS]          (defaults 2000 / 3)
# BASE=<commit> compares against another commit (it must still have main/render_core.hpp).
set -e
cd "$(dirname "$0")/.."
ROOT=$(pwd)
BASE=${BASE:-d11ce94}
FRAMES=${1:-2000}
REPS=${2:-3}
W=${WORK:-$ROOT/build/bench}
mkdir -p "$W"

if [ ! -d "$W/base" ]; then git worktree add -q --detach "$W/base" "$BASE"; fi
(cd "$W/base/main" && ${CXX:-g++} -O2 -std=c++17 -ffp-contract=off -DMMD_NEW -I. \
  "$ROOT/bench/legacy_host/legacy_host.cpp" texturepoly.cpp matrix4.cpp fvector2.cpp fvector3.cpp -o "$W/legacy_host")
# the pre-refactor renderer interpolates the physics with the old weights (fixed in 8a32d76), so the
# current code is built with them too: this compares the renderers, not the animation
DEFS="$DEFS -DPHYS_INTERP_LEGACY=1" tools/host_build.sh "$W/mmd_host" >/dev/null

echo "== pixel equality (600 frames from t=0, one worker)"
rm -rf "$W/img_old" "$W/img_new"; mkdir -p "$W/img_old" "$W/img_new"
"$W/legacy_host" render "$W/img_old" 0 600 >/dev/null
"$W/mmd_host" render "$W/img_new" 0 600 >/dev/null
if cmp -s "$W/img_old" "$W/img_new" 2>/dev/null || diff -rq "$W/img_old" "$W/img_new" >/dev/null; then
  echo "identical"
else
  diff -rq "$W/img_old" "$W/img_new" | head; echo "DIFFERENT"; exit 1
fi

PIN=""; command -v taskset >/dev/null && PIN="taskset -c 1"
echo "== time per frame, ms ($FRAMES frames x $REPS, alternating)"
i=0
while [ $i -lt "$REPS" ]; do
  printf 'legacy  '; $PIN "$W/legacy_host" bench 0 "$FRAMES" | sed -n 's/^STAGES //p'
  printf 'new     '; $PIN "$W/mmd_host" bench 0 "$FRAMES" | sed -n 's/^STAGES //p'
  printf 'new -j2 '; "$W/mmd_host" bench 0 "$FRAMES" -j 2 | sed -n 's/^STAGES //p'
  i=$((i + 1))
done
