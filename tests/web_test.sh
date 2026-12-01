#!/bin/sh
# Web build check: build the browser module (tools/web_build.sh), render the same frames with the PC build
# (one worker) and compare them in Node (tests/web_check.mjs: at most a few pixels per frame may differ,
# from the two libm). Needs em++ and node.
#   tests/web_test.sh [START=20] [FRAMES=60]
set -e
cd "$(dirname "$0")/.."
START=${1:-20}; FRAMES=${2:-60}
B=build/tests
mkdir -p $B
tools/web_build.sh build/web >/dev/null
tools/host_build.sh $B/mmd_host_web_ref >/dev/null
rm -rf $B/web_ref && mkdir -p $B/web_ref
$B/mmd_host_web_ref render $B/web_ref $START $FRAMES -j 1 >/dev/null
node tests/web_check.mjs build/web/mmd_web.js $B/web_ref $START $FRAMES
