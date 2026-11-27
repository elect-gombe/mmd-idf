#!/bin/sh
# Build the PC mirror (../esp32_mmd_src) with the new MMD runtime.
#   tools/pc_build.sh png   -> headless PNG renderer  (MMD_START / MMD_FRAMES / MMD_EVERY / MMD_OUT env)
#   tools/pc_build.sh sdl   -> SDL viewer (keys: p physics, e expression, c camera, s slow)
#   tools/pc_build.sh web   -> browser build (Emscripten, 240 x 320; PC_DEFS=-DPC_TALL for 320 x 480): mmd_web.js with the wasm inlined
# Extra converter args (e.g. --vmd dance.vmd --camera cam.vmd) via PMX2H_ARGS.
# PC_DEFS=-DPC_PORTRAIT renders at the ESP32 LCD's 240 x 320 (videos that match the device).
set -e
cd "$(dirname "$0")/.."
IDF=$(pwd); PC=$IDF/../esp32_mmd_src/main
PMX="$IDF/model_src/初音ミク＠1052式物理演算仕様 ver1.031/初音ミク@七葉1052式物理演算仕様ver1.032.pmx"
[ -n "$PMX2H_ARGS" ] || PMX2H_ARGS="--vmd $IDF/model_src/three_vmds/wavefile_v2.vmd --camera $IDF/model_src/three_vmds/wavefile_camera.vmd"
python3 -I tools/pmx2h.py "$PMX" "$PC/model1052.h" $PMX2H_ARGS
# shared with the ESP32 build: runtime, glue and the whole render path (so PC images check the ESP32 code)
cp main/mmd_types.h main/mmd_runtime.hpp main/mmd_glue.hpp main/fastrecip.hpp main/render_core.hpp \
   main/texturepoly.cpp main/texturepoly.hpp main/matrix4.hpp "$PC/"
SRC="$PC/3dmain.cpp $PC/texturepoly.cpp $PC/fvector2.cpp $PC/fvector3.cpp $PC/matrix4.cpp $PC/pc_main.cpp"
case "${1:-png}" in
  png) g++ -O2 -std=c++17 -DMMD_NEW -DPC_PNG $PC_DEFS -pthread -I "$PC" $SRC -o "${OUT:-/tmp/mmd_new_png}" ;;
  web) em++ -O3 -std=c++17 -DMMD_NEW -DPC_PNG -DPC_WEB -DPC_PORTRAIT $PC_DEFS -I "$PC" $SRC -o "${OUT:-/tmp/mmd_web.js}" \
         -sASYNCIFY -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=64MB -sSINGLE_FILE=1 -sSINGLE_FILE_BINARY_ENCODE=0 -sENVIRONMENT=web \
         -sEXPORTED_RUNTIME_METHODS=HEAPU16,ENV -sMODULARIZE=1 -sEXPORT_NAME=createMMD ;;
  sdl) g++ -O2 -std=c++17 -DMMD_NEW -DPC_PNG -DUSE_SDL -pthread -I "$PC" $(sdl2-config --cflags) -I"$(sdl2-config --prefix)/include" $SRC $(sdl2-config --libs) -o "${OUT:-/tmp/mmd_new_sdl}" ;;
esac
echo built "${OUT:-/tmp/mmd_new_$1}"   # web: /tmp/mmd_web.js
