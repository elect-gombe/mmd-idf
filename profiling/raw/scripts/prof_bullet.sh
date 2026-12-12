#!/bin/bash
# Bullet build with the sampling profiler (1 s window at 100 us per core) -> pcprof_bullet.txt + analysis
W=/Users/t/Documents/deepseek-harness/default-workspace/mmd-work
export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf5.3_py3.14_env
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $W/exp
P=${PORT:-/dev/cu.usbserial-110}
ARGS=(-B build_bprof -D SDKCONFIG=$W/exp/build_bprof/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.bullet.defaults")
export MMD_BULLET_SRC=$W/bullet/Bullet-version_1/bullet/src MMD_BULLET_LIB=$W/bullet/lib/libbullet_esp32s3.a MMD_PCPROF=1
idf.py "${ARGS[@]}" build > $W/build_bprof.log 2>&1 || { echo build failed; grep -m5 -A5 error $W/build_bprof.log; exit 1; }
idf.py "${ARGS[@]}" -p $P flash > $W/flash_bprof.log 2>&1 || { echo flash failed; tail -5 $W/flash_bprof.log; exit 1; }
python tools/pcprof.py capture --port $P --out $W/pcprof_bullet.txt || exit 1
python tools/pcprof.py analyze $W/pcprof_bullet.txt --elf build_bprof/mmd_idf.elf --top 40 > $W/pcprof_bullet_report.txt 2>&1
head -150 $W/pcprof_bullet_report.txt
