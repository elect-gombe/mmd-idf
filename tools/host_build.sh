#!/bin/sh
# Build the host (PC) front end of the portable core.
#   tools/host_build.sh [OUT]          -> OUT (default build/host/mmd_host)
# DEFS="-DTALL480=1 ..." passes config overrides (core/config.hpp), CXX picks the compiler.
# -ffp-contract=off keeps float results independent of FMA fusion (bit-exact regression images).
set -e
cd "$(dirname "$0")/.."
OUT=${1:-build/host/mmd_host}
mkdir -p "$(dirname "$OUT")"
${CXX:-g++} -O2 -std=c++17 -ffp-contract=off -Wall -Wextra -Wno-unused-parameter $DEFS \
  -I main -I main/core/model -I main/model -pthread \
  host/host_main.cpp main/core/anim/scene.cpp main/core/render/raster.cpp main/core/render/mesh.cpp \
  main/core/render/renderer.cpp main/core/render/floor.cpp \
  -o "$OUT"
echo "built $OUT"
