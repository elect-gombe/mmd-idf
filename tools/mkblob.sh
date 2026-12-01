#!/bin/sh
# tools/mkblob.sh: build tools/mkblob.cpp on the host and write main/model/model_blob.bin + model_blob_id.h
# from main/model/model1052.h (run after tools/pmx2h.py regenerates the header). Flash the blob with tools/flash_blob.sh.
set -e
cd "$(dirname "$0")/.."
c++ -O1 -std=c++17 -I main -I main/core/model -I main/model -o /tmp/mmd_mkblob tools/mkblob.cpp
/tmp/mmd_mkblob main/model/model_blob.bin main/model/model_blob_id.h
