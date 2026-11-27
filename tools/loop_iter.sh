#!/bin/sh
# One optimisation-loop iteration:
#   tools/loop_iter.sh NAME [BASE]
# 1. PC build + render the fixed frames, compare with BASE's images (default: base)
# 2. ESP32 build + flash, capture normal PROF windows and one profiled frame
# 3. summary JSON + timeline JSON, diff against BASE's summary
# Results go to $LOOP_DIR/NAME (default: ./loop/NAME).
set -e
cd "$(dirname "$0")/.."
NAME=$1; BASE=${2:-base}
L=${LOOP_DIR:-$(pwd)/loop}; D=$L/$NAME; mkdir -p "$D"
PORT=${PORT:-/dev/cu.usbserial-110}
HPY=${HPY:-/opt/homebrew/bin/python3}   # host python with numpy/PIL (export.sh puts the IDF venv first)

echo "== [$NAME] PC build + render"
PATH="$(dirname "$HPY"):$PATH" OUT=$L/mmdpng ./tools/pc_build.sh png >/dev/null
MMD_PNG_BIN=$L/mmdpng "$HPY" tools/regress.py render "$D/pc" >/dev/null
if [ "$NAME" != "$BASE" ]; then
  "$HPY" tools/regress.py compare "$L/$BASE/pc" "$D/pc" --sheet "$D/pc_diff.png" | tee "$D/pc_compare.txt" || true
fi

echo "== [$NAME] ESP32 build + flash ${VARIANT:+(variant: $VARIANT)}"
# VARIANT="MEM_BUF_PSRAM=1 MEM_TEX_FLASH=1": placement switches for this run only (main/variant.h)
VH=main/variant.h
printf '/* placement experiments: tools/loop_iter.sh writes VARIANT here for a run (see MEM_* in 3dmain.cpp) */\n' > $VH
for kv in PCPROF=1 $VARIANT; do echo "#define ${kv%%=*} ${kv#*=}" >> $VH; done
trap 'printf "/* placement experiments: tools/loop_iter.sh writes VARIANT here for a run (see MEM_* in 3dmain.cpp) */\n" > main/variant.h' EXIT
if ! idf.py -p "$PORT" build flash > "$D/build.log" 2>&1 || ! grep -q "^Done" "$D/build.log"; then
  grep -E "error" "$D/build.log" | head -20; echo "build/flash FAILED: see $D/build.log"; exit 1
fi
cp build/mmd_idf.elf "$D/mmd_idf.elf"

echo "== [$NAME] capture"
python3 tools/pcprof.py capture --port "$PORT" --out "$D/raw.txt" --timeout 150
python3 tools/pcprof.py summary "$D/raw.txt" --elf "$D/mmd_idf.elf" --out "$D/summary.json" >/dev/null
cp "$D/raw.txt.timeline.json" "$D/frame.json"
python3 tools/pcprof.py analyze "$D/raw.txt" --elf "$D/mmd_idf.elf" --top 15 > "$D/hotspots.txt"
if [ "$NAME" != "$BASE" ]; then
  python3 tools/pcprof.py diff "$L/$BASE/summary.json" "$D/summary.json" | tee "$D/diff.txt"
else
  cat "$D/summary.json"
fi
