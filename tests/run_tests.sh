#!/bin/sh
# Host test suite.
#   tests/run_tests.sh          unit + pipeline tests, sanitizer run, config variants, image regression
#   QUICK=1 tests/run_tests.sh  unit tests only
# Exit status 0 only if every step passed.
set -e
cd "$(dirname "$0")/.."
B=build/tests
mkdir -p "$B"
CORE="main/core/anim/scene.cpp main/core/render/raster.cpp main/core/render/mesh.cpp main/core/render/renderer.cpp main/core/render/floor.cpp"
INC="-I main -I main/core/model -I main/model"
fail=0
step() { printf '\n== %s\n' "$1"; }

step "unit + pipeline tests (-O2)"
${CXX:-g++} -O2 -std=c++17 -ffp-contract=off -Wall -Wextra -Wno-unused-parameter $INC -pthread tests/unit_tests.cpp $CORE -o $B/unit_tests
$B/unit_tests || fail=1
[ -n "$QUICK" ] && exit $fail

step "unit + pipeline tests with MEM_LEAN=1 (physics rows outside the runtime)"
${CXX:-g++} -O2 -std=c++17 -ffp-contract=off -Wall -Wextra -Wno-unused-parameter -DMEM_LEAN=1 $INC -pthread tests/unit_tests.cpp $CORE -o $B/unit_tests_lean
$B/unit_tests_lean || fail=1

step "unit tests under AddressSanitizer + UBSan"
${CXX:-g++} -O1 -g -std=c++17 -fsanitize=address,undefined -fno-sanitize=float-cast-overflow -fno-omit-frame-pointer \
  $INC -pthread tests/unit_tests.cpp $CORE -o $B/unit_tests_asan
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 $B/unit_tests_asan > $B/asan.log 2>&1 && tail -1 $B/asan.log || { tail -30 $B/asan.log; fail=1; }

step "unit tests under ThreadSanitizer (2 workers)"
${CXX:-g++} -O1 -g -std=c++17 -fsanitize=thread $INC -pthread tests/unit_tests.cpp $CORE -o $B/unit_tests_tsan
MMD_TEST_FRAMES=150 TSAN_OPTIONS=halt_on_error=0 $B/unit_tests_tsan > $B/tsan.log 2>&1 || true
tail -1 $B/tsan.log
grep -q "^[0-9]* checks, 0 failed" $B/tsan.log || fail=1
# expected reports: the two workers' writes to the shared band buffers (span<>, see docs/TESTING.md);
# anything else is a real race
python3 - $B/tsan.log <<'PY' || fail=1
import re, sys
blocks = open(sys.argv[1]).read().split('WARNING: ThreadSanitizer')[1:]
other = [b for b in blocks if not all('span<' in f for f in re.findall(r'#0 (\S+)', b)[:2])]
print('TSan reports: %d in band-buffer spans (expected), %d elsewhere' % (len(blocks) - len(other), len(other)))
for b in other[:3]: print(b[:1500])
sys.exit(1 if other else 0)
PY

step "config variants build and render"
for v in "-DTALL480=1" "-DDRAW_NLINES=20" "-DDRAW_NLINES=80" "-DTEX_HALF_MASK=0" "-DUNIQ_VERTS=0 -DX_INSIDE=0 -DNOKEY_SPANS=0" "-DRC_GEN_CHUNK=1 -DMAXPROC_POLYNUM=256" "-DMEM_LEAN=1"; do
  n=$(echo "$v" | tr -c 'A-Za-z0-9' _)
  DEFS="$v" tools/host_build.sh $B/host_$n >/dev/null
  $B/host_$n bench 20 60 -j 2 | sed "s/^STAGES/$v:/" || fail=1
done

step "image regression: results of render-equivalent variants vs. the default"
tools/host_build.sh $B/mmd_host >/dev/null
python3 tools/regress.py render $B/img_default --bin $B/mmd_host >/dev/null
for v in "-DUNIQ_VERTS=0 -DX_INSIDE=0 -DNOKEY_SPANS=0" "-DDRAW_NLINES=20" "-DDRAW_NLINES=80" "-DRC_GEN_CHUNK=1 -DMAXPROC_POLYNUM=256" "-DMEM_LEAN=1"; do
  n=$(echo "$v" | tr -c 'A-Za-z0-9' _)
  python3 tools/regress.py render $B/img_$n --bin $B/host_$n >/dev/null
  printf '%s: ' "$v"; python3 tools/regress.py compare $B/img_default $B/img_$n | tail -1 || fail=1
done
printf -- '-j 2: '
python3 tools/regress.py render $B/img_j2 --bin $B/mmd_host -j 2 >/dev/null
python3 tools/regress.py compare $B/img_default $B/img_j2 | tail -1 || fail=1

step "pixel equality and speed vs. the pre-refactor renderer"
tools/bench_compare.sh 1000 1 || fail=1

step "web build vs. PC build"
if command -v em++ >/dev/null && command -v node >/dev/null; then tests/web_test.sh || fail=1; else echo "skipped (no em++ / node; CI runs it in the web-build job)"; fi

step "component micro-benchmark"
${CXX:-g++} -O2 -std=c++17 -ffp-contract=off $INC bench/micro_bench.cpp $CORE -o build/micro_bench
build/micro_bench 100 10 | grep -v "^TEX_HALF\|^uniq" || fail=1

printf '\n== %s\n' "$([ $fail = 0 ] && echo ALL PASSED || echo FAILURES)"
exit $fail
