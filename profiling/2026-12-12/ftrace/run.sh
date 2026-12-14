#!/bin/bash
# Baseline loop (FTRACE=0) and frame trace (FTRACE=1) of the default 240x320 build, on the bench board.
#   profiling/ftrace/run.sh [base] [trace]      (both by default)
set -e
R=$(cd "$(dirname "$0")/../.." && pwd); O=$R/profiling/ftrace
export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf5.3_py3.14_env
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $R
PORT=""
for p in /dev/cu.usbserial*; do
  [ -e "$p" ] || continue
  python $IDF_PATH/components/esptool_py/esptool/esptool.py -p $p chip_id 2>/dev/null | grep -qi "90:70:69:35:37:9c" && PORT=$p
done
[ -n "$PORT" ] || { echo "bench board (MAC 90:70:69:35:37:9c) not found"; ls /dev/cu.usb*; exit 1; }
echo "port $PORT"
VH=main/variant.h; HDR='/* placement experiments: tools/loop_iter.sh writes VARIANT here for a run (see docs/CONFIG.md) */'
trap "printf '%s\n' '$HDR' > $VH" EXIT
for step in ${@:-base trace}; do
  printf '%s\n' "$HDR" > $VH
  [ $step = trace ] && echo "#define FTRACE 1" >> $VH
  B=build_ftrace_$step
  idf.py -B $B build > $O/build_$step.log 2>&1 || { echo "$step build failed"; grep -m10 -B2 -A6 "error" $O/build_$step.log; exit 1; }
  idf.py -B $B -p $PORT flash > $O/flash_$step.log 2>&1 || { echo "$step flash failed"; tail -5 $O/flash_$step.log; exit 1; }
  if [ $step = base ]; then
    python tools/device_fps.py --port $PORT --seconds 100 --skip 0 --skip-ft 2 --frames $O/base_frames.txt > $O/base_fps.txt 2> $O/base_console.log
    cat $O/base_fps.txt
  else
    python tools/ftrace.py capture --port $PORT --out $O/trace_raw.log --timeout 400
  fi
  (cd $B && shasum -a 256 mmd_idf.elf) > $O/elf_$step.sha256
done
