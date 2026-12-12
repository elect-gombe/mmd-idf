#!/bin/bash
W=/Users/t/Documents/deepseek-harness/default-workspace/mmd-work
export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf5.3_py3.14_env
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $W/exp
MMD_BULLET_SRC=$W/bullet/Bullet-version_1/bullet/src MMD_BULLET_LIB=$W/bullet/lib/libbullet_esp32s3.a \
  idf.py -B build_bullet build > $W/build_bullet.log 2>&1 || { echo build failed; grep -m5 error $W/build_bullet.log; exit 1; }
NOBLOB=1 VARIANTS=bullet $W/measure_bullet.sh
grep -a -c "Guru" $W/console_bullet.log
