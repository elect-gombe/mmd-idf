#!/bin/bash
# 100 s base run of the normal build, 400-frame FTRACE trace from anim 20.0 s, then the normal build flashed again.
set -e
R=$(cd "$(dirname "$0")/../.." && pwd); O=$R/profiling/hud_box_px80
export IDF_PYTHON_ENV_PATH=${IDF_PYTHON_ENV_PATH:-$HOME/.espressif/python_env/idf5.3_py3.14_env}
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $R
PORT=""
for p in /dev/cu.usbserial*; do
  [ -e "$p" ] || continue
  python $IDF_PATH/components/esptool_py/esptool/esptool.py -p $p chip_id 2>/dev/null | grep -qi "90:70:69:35:37:9c" && PORT=$p
done
[ -n "$PORT" ] || { echo "bench board not found"; exit 1; }
echo "port $PORT"
VH=main/variant.h; HDR='/* placement experiments: tools/loop_iter.sh writes VARIANT here for a run (see docs/CONFIG.md) */'
trap "printf '%s\n' '$HDR' > $VH" EXIT
setv() { printf '%s\n' "$HDR" > $VH; for d in MEM_LEAN=1 LCD_NBUF=5 LCD_POOL_PACK=1 LCD_PX_HZ=80000000 "$@"; do echo "#define ${d%%=*} ${d#*=}" >> $VH; done; }
# base: normal build (already built), flash again for a clean start
setv
idf.py -B build_hudbox_px80 build > $O/build_base.log 2>&1 || { echo base build failed; exit 1; }
idf.py -B build_hudbox_px80 -p $PORT flash > $O/flash_base.log 2>&1 || { echo base flash failed; exit 1; }
(cd build_hudbox_px80 && shasum -a 256 mmd_idf.elf) > $O/elf_base.sha256
( sleep 15; W=/Users/t/Documents/deepseek-harness/default-workspace/h264_lcd/tools/WebcamHelper.app; for i in 1 2 3; do open -n $W --args $O/photo$i.jpg; sleep 10; done ) &
python tools/device_fps.py --port $PORT --seconds 100 --skip 0 --skip-ft 2 --frames $O/base_frames.txt > $O/base_fps.txt 2> $O/base_console.log
wait; cat $O/base_fps.txt
grep -E "lcd: SPI|MEMSTEP|MEM_LEAN|^MEM |SEND POOL|heap:|abort|panic|Guru|rst:" $O/base_console.log || true
# trace
setv FTRACE=1
idf.py -B build_hudbox_px80_trace build > $O/build_trace.log 2>&1 || { echo trace build failed; grep -B2 -A8 error $O/build_trace.log | head -60; exit 1; }
idf.py -B build_hudbox_px80_trace -p $PORT flash > $O/flash_trace.log 2>&1 || { echo trace flash failed; exit 1; }
(cd build_hudbox_px80_trace && shasum -a 256 mmd_idf.elf) > $O/elf_trace.sha256
python tools/ftrace.py capture --port $PORT --out $O/trace_raw.log --timeout 400
python tools/ftrace.py analyze $O/trace_raw.log --out $O/frames.json --summary $O/summary.txt
grep -A12 "SPI line" $O/summary.txt || true
# leave the normal build running
printf '%s\n' "$HDR" > $VH; for d in MEM_LEAN=1 LCD_NBUF=5 LCD_POOL_PACK=1; do echo "#define ${d%%=*} ${d#*=}" >> $VH; done
idf.py -B build_hudbox build > $O/build_final_40mhz.log 2>&1 || { echo final build failed; exit 1; }
idf.py -B build_hudbox -p $PORT flash > $O/flash_final.log 2>&1 || { echo final flash failed; exit 1; }
python tools/device_fps.py --port $PORT --seconds 10 --skip 0 --skip-ft 2 > $O/final_fps.txt 2> $O/final_console.log || true
grep "lcd: SPI" $O/final_console.log; echo FINAL_FLASH_OK
