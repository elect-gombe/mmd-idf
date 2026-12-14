#!/bin/sh
# Bytes each band sends (BandPresenter, device defaults) on the host, and how many bands in flight a packed
# send pool (LCD_POOL_PACK) holds compared with fixed band buffers of the same memory.
#   tests/band_bytes_check.sh [START_S] [FRAMES] [FPS]      (defaults 20 600 71)
set -e
cd "$(dirname "$0")/.."
B=build/band_bytes; mkdir -p $B
${CXX:-g++} -O2 -std=c++17 -ffp-contract=off $DEFS -I . -I main -I main/core/model -I main/model -pthread tests/band_bytes_check.cpp \
  main/app/esp32/band_presenter.cpp main/core/anim/scene.cpp main/core/render/raster.cpp main/core/render/mesh.cpp \
  main/core/render/renderer.cpp main/core/render/floor.cpp -o $B/band_bytes_check
$B/band_bytes_check "${1:-20}" "${2:-600}" "${3:-71}" | grep -v "^TEX_HALF\|^uniq"
