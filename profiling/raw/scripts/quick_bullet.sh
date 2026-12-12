#!/bin/bash
# build_bullet -> flash -> 15 s of console (console_quick.log); prints the interesting lines
W=/Users/t/Documents/deepseek-harness/default-workspace/mmd-work
export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf5.3_py3.14_env
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $W/exp
MMD_BULLET_SRC=$W/bullet/Bullet-version_1/bullet/src MMD_BULLET_LIB=$W/bullet/lib/libbullet_esp32s3.a \
  idf.py -B build_bullet -D SDKCONFIG=$W/exp/build_bullet/sdkconfig -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.bullet.defaults" build > $W/build_bullet.log 2>&1 || { echo build failed; grep -m5 -B2 -A5 "error" $W/build_bullet.log; exit 1; }
idf.py -B build_bullet -D SDKCONFIG=$W/exp/build_bullet/sdkconfig -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.bullet.defaults" -p ${PORT:-/dev/cu.usbserial-110} flash > $W/flash_bullet.log 2>&1 || { echo flash failed; tail -5 $W/flash_bullet.log; exit 1; }
python tools/device_fps.py --port ${PORT:-/dev/cu.usbserial-110} --seconds ${SECS:-15} --skip 0 > $W/fps_quick.txt 2> $W/console_quick.log
grep -a -E "bt_|heap:|Guru|^FPS|MMD_PROF |tri pool" $W/console_quick.log | head -${LINES_OUT:-20}
bt=$(grep -a -m1 "Backtrace" $W/console_quick.log | grep -o "0x[0-9a-f]*:" | tr -d : | head -10)
[ -n "$bt" ] && xtensa-esp32s3-elf-addr2line -pfC -e build_bullet/mmd_idf.elf $bt | cut -c1-150
exit 0
