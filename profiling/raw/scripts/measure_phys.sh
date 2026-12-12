#!/bin/bash
# build_phys (from-scratch physics, phys_world.cpp) -> flash -> ~100 s console (one dance loop)
W=/Users/t/Documents/deepseek-harness/default-workspace/mmd-work
export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf5.3_py3.14_env
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $W/exp
CFG="-D SDKCONFIG=$W/exp/build_phys/sdkconfig -D SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.bullet.defaults"
MMD_PHYS=1 idf.py -B build_phys $CFG build > $W/build_phys.log 2>&1 || { echo build failed; grep -m8 -B2 -A5 "error" $W/build_phys.log; exit 1; }
grep -E "Total sizes|DIRAM|Flash Code" -A0 $W/build_phys.log | head -3
PORT=""
for p in /dev/cu.usbserial*; do
  [ -e "$p" ] || continue
  python $IDF_PATH/components/esptool_py/esptool/esptool.py -p $p chip_id 2>/dev/null | grep -qi "90:70:69:35:37:9c" && PORT=$p
done
[ -n "$PORT" ] || { echo "bench board not found"; ls /dev/cu.usb*; exit 1; }
echo "port $PORT"
idf.py -B build_phys $CFG -p $PORT flash > $W/flash_phys.log 2>&1 || { echo flash failed; tail -5 $W/flash_phys.log; exit 1; }
python tools/device_fps.py --port $PORT --seconds ${SECS:-100} > $W/fps_phys.txt 2> $W/console_phys.log
cat $W/fps_phys.txt
grep -a "MMD_PROF " $W/console_phys.log | awk '{for(i=2;i<=NF;i++){split($i,a,"=");if(a[2]!=""){s[a[1]]+=a[2];if(a[2]>m[a[1]])m[a[1]]=a[2];n[a[1]]++}}} END{for(k in s) printf "%s avg=%.3f max=%.3f\n", k, s[k]/n[k], m[k]}' | sort
grep -a -i -E "abort|panic|guru|overflow|assert" $W/console_phys.log | head -5
bt=$(grep -a -m1 "Backtrace" $W/console_phys.log | grep -o "0x[0-9a-f]*:" | tr -d : | head -10)
[ -n "$bt" ] && xtensa-esp32s3-elf-addr2line -pfC -e build_phys/mmd_idf.elf $bt | cut -c1-150
exit 0
