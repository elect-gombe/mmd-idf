#!/bin/bash
# Flash build_plain and build_bullet in turn, ~100 s of console each (one dance loop), summary + physics time
W=/Users/t/Documents/deepseek-harness/default-workspace/mmd-work
export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf5.3_py3.14_env
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $W/exp
PORT=""
for p in /dev/cu.usbserial*; do
  [ -e "$p" ] || continue
  python $IDF_PATH/components/esptool_py/esptool/esptool.py -p $p chip_id 2>/dev/null | grep -qi "90:70:69:35:37:9c" && PORT=$p
done
[ -n "$PORT" ] || { echo "bench board (MAC 90:70:69:35:37:9c) not found"; ls /dev/cu.usb*; exit 1; }
echo "port $PORT"
[ -n "$NOBLOB" ] || tools/flash_blob.sh $PORT > $W/flash_blob.log 2>&1 || { echo "blob flash failed"; tail -5 $W/flash_blob.log; exit 1; }
for b in ${VARIANTS:-plain bullet}; do
  idf.py -B build_$b -p $PORT flash > $W/flash_$b.log 2>&1 || { echo "$b flash failed"; tail -5 $W/flash_$b.log; continue; }
  python tools/device_fps.py --port $PORT --seconds 100 > $W/fps_$b.txt 2> $W/console_$b.log
  echo "== $b"; cat $W/fps_$b.txt
  grep MMD_PROF $W/console_$b.log | awk '{for(i=2;i<=NF;i++){split($i,a,"=");if(a[1]!="ms"&&a[2]!=""){s[$1" "a[1]]+=a[2];n[$1" "a[1]]++}}} END{for(k in s) printf "%s=%.3f\n", k, s[k]/n[k]}' | sort
  grep -i -E "abort|panic|guru|overflow|assert" $W/console_$b.log | head -5
done
