#!/bin/sh
# Physics interpolation check (see tests/phys_interp_check.cpp): the accumulator model for three
# interpolation formulas, then the real runtime (runtime.hpp as it is) at 60..120 fps.
#   tests/phys_interp_check.sh [START_S] [SECONDS]
set -e
cd "$(dirname "$0")/.."
B=build/phys_interp
mkdir -p "$B"
F="-O2 -std=c++17 -ffp-contract=off -Wall -Wextra -Wno-unused-parameter"
${CXX:-g++} $F tests/phys_interp_check.cpp -o $B/model
${CXX:-g++} $F -DPHYS_CHECK_RUNTIME -I main -I main/core/model -I main/model -pthread tests/phys_interp_check.cpp -o $B/runtime
$B/model
$B/runtime runtime "${1:-20}" "${2:-8}" | sed -n '/^==/,$p'
