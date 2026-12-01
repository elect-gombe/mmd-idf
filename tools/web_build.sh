#!/bin/sh
# Build the browser front end (host/web_main.cpp) with Emscripten.
#   tools/web_build.sh [OUTDIR]        -> OUTDIR/mmd_web.js (wasm inlined) + OUTDIR/index.html (default build/web)
# Open OUTDIR/index.html from a local web server (python3 -m http.server -d build/web).
# DEFS="-DTALL480=1 ..." passes config overrides (core/config.hpp) as in tools/host_build.sh; EXPORT_NAME
# (default createMMD) names the factory, so a page can load two builds side by side.
# The module also loads in Node (tests/web_check.mjs compares its frames with the PC build's).
# -ffp-contract=off as in the PC build; libm (sinf, powf ...) still differs, so frames match to a few pixels.
set -e
cd "$(dirname "$0")/.."
OUT=${1:-build/web}
mkdir -p "$OUT"
${EMXX:-em++} -O3 -std=c++17 -ffp-contract=off -Wall -Wextra -Wno-unused-parameter $DEFS \
  -I main -I main/core/model -I main/model \
  host/web_main.cpp main/core/anim/scene.cpp main/core/render/raster.cpp main/core/render/mesh.cpp \
  main/core/render/renderer.cpp main/core/render/floor.cpp \
  -sASYNCIFY -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=64MB -sSINGLE_FILE=1 -sENVIRONMENT=web,node \
  -sEXPORTED_RUNTIME_METHODS=HEAPU16,ENV -sMODULARIZE=1 -sEXPORT_NAME=${EXPORT_NAME:-createMMD} \
  -o "$OUT/mmd_web.js"
cp host/web/index.html "$OUT/index.html"
echo "built $OUT/mmd_web.js"
