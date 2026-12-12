#!/bin/bash
# sampling profile (1 s, 100 us per core) of the from-scratch physics build and the Bullet build, physics on core 1 in both
W=/Users/t/Documents/deepseek-harness/default-workspace/mmd-work
export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf5.3_py3.14_env
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $W/exp
P=${PORT:-/dev/cu.usbserial-110}
for v in ${VARIANTS:-phys bullet}; do
  B=build_prof_$v
  ARGS=(-B $B -D SDKCONFIG=$W/exp/$B/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.bullet.defaults")
  if [ $v = phys ]; then ENVS="MMD_PHYS=1"; else ENVS="MMD_BULLET_SRC=$W/bullet/Bullet-version_1/bullet/src MMD_BULLET_LIB=$W/bullet/lib/libbullet_esp32s3.a"; fi
  env $ENVS MMD_PCPROF=1 idf.py "${ARGS[@]}" build > $W/build_prof_$v.log 2>&1 || { echo "$v build failed"; grep -m5 -A5 error $W/build_prof_$v.log; continue; }
  env $ENVS MMD_PCPROF=1 idf.py "${ARGS[@]}" -p $P flash > $W/flash_prof_$v.log 2>&1 || { echo "$v flash failed"; tail -5 $W/flash_prof_$v.log; continue; }
  python tools/pcprof.py capture --port $P --out $W/pcprof_$v.txt > /dev/null || { echo "$v capture failed"; continue; }
  python tools/pcprof.py analyze $W/pcprof_$v.txt --elf $B/mmd_idf.elf --top 40 > $W/pcprof_${v}_report.txt 2>&1
  echo "== $v done"
done
