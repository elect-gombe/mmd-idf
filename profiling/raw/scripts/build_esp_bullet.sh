#!/bin/bash
# ESP32-S3 builds of the experiment worktree: build_plain (custom solver) and build_bullet (MMD_BULLET)
W=/Users/t/Documents/deepseek-harness/default-workspace/mmd-work
export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf5.3_py3.14_env
. ~/esp/esp-idf/export.sh >/dev/null 2>&1
cd $W/exp
[ -f sdkconfig ] || idf.py set-target esp32s3 >/dev/null
idf.py -B build_plain build > $W/build_plain.log 2>&1; echo "plain exit=$?"
MMD_BULLET_SRC=$W/bullet/Bullet-version_1/bullet/src MMD_BULLET_LIB=$W/bullet/lib/libbullet_esp32s3.a \
  idf.py -B build_bullet build > $W/build_bullet.log 2>&1; echo "bullet exit=$?"
for b in plain bullet; do tail -3 $W/build_$b.log | grep -i -E "binary size|error" ; done
