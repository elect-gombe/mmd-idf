#!/bin/sh
# tools/flash_blob.sh [PORT]: write main/model/model_blob.bin into the "model" partition (offset from partitions.csv).
# Only needed when the blob changes (tools/mkblob.sh after regenerating main/model/model1052.h): the app then
# reflashes alone with idf.py app-flash.
set -e
cd "$(dirname "$0")/.."
OFF=$(awk -F, '$1 ~ /^model/ {gsub(/ /, "", $4); print $4}' partitions.csv)
[ -n "$OFF" ] || { echo "no model partition in partitions.csv"; exit 1; }
python "$IDF_PATH/components/esptool_py/esptool/esptool.py" --chip esp32s3 --port "${1:-/dev/cu.usbserial-110}" \
  --baud 921600 write_flash "$OFF" main/model/model_blob.bin
