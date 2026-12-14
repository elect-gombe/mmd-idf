#!/bin/bash
set -e
R=$(cd "$(dirname "$0")/../.." && pwd); O=$R/profiling/send_pool_hud
export IDF_PYTHON_ENV_PATH=${IDF_PYTHON_ENV_PATH:-$HOME/.espressif/python_env/idf5.3_py3.14_env}
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $R
PORT=""
for p in /dev/cu.usbserial*; do
  [ -e "$p" ] || continue
  python $IDF_PATH/components/esptool_py/esptool/esptool.py -p $p chip_id 2>/dev/null | grep -qi "90:70:69:35:37:9c" && PORT=$p
done
[ -n "$PORT" ] || { echo "bench board not found"; ls /dev/cu.usb*; exit 1; }
echo "port $PORT"
VH=main/variant.h; HDR='/* placement experiments: tools/loop_iter.sh writes VARIANT here for a run (see docs/CONFIG.md) */'
trap "printf '%s\n' '$HDR' > $VH" EXIT
printf '%s\n' "$HDR" > $VH
for d in MEM_LEAN=1 LCD_NBUF=5 LCD_POOL_PACK=1; do echo "#define ${d%%=*} ${d#*=}" >> $VH; done
B=build_pool_pool96_hud
idf.py -B $B build > $O/build.log 2>&1 || { echo BUILD FAILED; grep -B2 -A8 "error" $O/build.log | head -80; exit 1; }
grep -i "warning" $O/build.log | grep -v "^--" | sort -u | head -20 || true
idf.py -B $B -p $PORT flash > $O/flash.log 2>&1 || { echo FLASH FAILED; tail -5 $O/flash.log; exit 1; }
tail -3 $O/flash.log
(cd $B && shasum -a 256 mmd_idf.elf) > $O/elf.sha256
python tools/device_fps.py --port $PORT --seconds 60 --skip 0 --skip-ft 2 --frames $O/frames.txt > $O/fps.txt 2> $O/console.log
cat $O/fps.txt
grep -E "MEMSTEP|MEM_LEAN|^MEM |SEND POOL|heap:|abort|panic|Guru|rst:|E \(|W \(" $O/console.log | head -40 || true
grep "FPS:" $O/console.log | head -70
