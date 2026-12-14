#!/bin/bash
# Band-buffer count vs. internal RAM reuse (docs/MEMORY.md), on the bench board.
#   profiling/ram_reuse/run.sh [config ...]      (all configs below by default)
# Per config: a 100 s base run (FTRACE=0) and a 400-frame trace from 20.1 s (FTRACE=1), as profiling/ftrace/run.sh.
# Results go to profiling/ram_reuse/<config>/: base_fps.txt, base_console.log (boot log with MEMSTEP / MEM_LEAN
# / heap lines), trace_raw.log, frames.json, summary.txt (ends with the "SPI line over the trace" lines).
set -e
R=$(cd "$(dirname "$0")/../.." && pwd); O=$R/profiling/physinterp
export IDF_PYTHON_ENV_PATH=${IDF_PYTHON_ENV_PATH:-$HOME/.espressif/python_env/idf5.3_py3.14_env}
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $R
PORT=""
for p in /dev/cu.usbserial*; do
  [ -e "$p" ] || continue
  python $IDF_PATH/components/esptool_py/esptool/esptool.py -p $p chip_id 2>/dev/null | grep -qi "90:70:69:35:37:9c" && PORT=$p
done
[ -n "$PORT" ] || { echo "bench board (MAC 90:70:69:35:37:9c) not found"; ls /dev/cu.usb*; exit 1; }
echo "port $PORT"
defs() {
  case $1 in
    def)    echo "" ;;                                  # same layout as 772009b
    lean4)  echo "MEM_LEAN=1" ;;
    lean5)  echo "MEM_LEAN=1 LCD_NBUF=5" ;;
    lean6)  echo "MEM_LEAN=1 LCD_NBUF=6" ;;
    nb5)    echo "LCD_NBUF=5" ;;                        # 5 buffers without the reuse (pool goes to PSRAM)
    *) echo "unknown config $1" >&2; exit 1 ;;
  esac
}
VH=main/variant.h; HDR='/* placement experiments: tools/loop_iter.sh writes VARIANT here for a run (see docs/CONFIG.md) */'
trap "printf '%s\n' '$HDR' > $VH" EXIT
for cfg in ${@:-def lean4 lean5 lean6 nb5}; do
  D=$(defs $cfg); mkdir -p $O/$cfg
  for step in base trace; do
    printf '%s\n' "$HDR" > $VH
    for d in $D; do echo "#define ${d%%=*} ${d#*=}" >> $VH; done
    [ $step = trace ] && echo "#define FTRACE 1" >> $VH
    B=build_phys_${cfg}_$step
    echo "== $cfg $step: $D"
    idf.py -B $B build > $O/$cfg/build_$step.log 2>&1 || { echo "$cfg $step build failed"; grep -m10 -B2 -A6 "error" $O/$cfg/build_$step.log; exit 1; }
    idf.py -B $B -p $PORT flash > $O/$cfg/flash_$step.log 2>&1 || { echo "$cfg $step flash failed"; tail -5 $O/$cfg/flash_$step.log; exit 1; }
    if [ $step = base ]; then
      python tools/device_fps.py --port $PORT --seconds 100 --skip 0 --skip-ft 2 --frames $O/$cfg/base_frames.txt > $O/$cfg/base_fps.txt 2> $O/$cfg/base_console.log
      cat $O/$cfg/base_fps.txt
      grep -E "MEMSTEP|MEM_LEAN|^MEM |heap:|physics rows" $O/$cfg/base_console.log || true
    else
      python tools/ftrace.py capture --port $PORT --out $O/$cfg/trace_raw.log --timeout 400
      python tools/ftrace.py analyze $O/$cfg/trace_raw.log --out $O/$cfg/frames.json --summary $O/$cfg/summary.txt
      grep -A12 "SPI line" $O/$cfg/summary.txt || true
    fi
    (cd $B && shasum -a 256 mmd_idf.elf) > $O/$cfg/elf_$step.sha256
  done
done
