#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export root=$PWD
export m8_frozen=/home/jian/m1_r1_ws/run/m1-build
export authors=/home/jian/m8_rms_upstream
historical=/home/jian/m8_final_ws/run
mkdir -p run/build
if [[ ! -e run/rms ]]; then ln -s "$historical/rms" run/rms; fi
python3 docs/m8_full/overlay.py "$historical/causal.cpp" run/build/causal.cpp
if [[ "${M8_GICP_EXACT_AABB_GUARD:-0}" == 1 ]]; then
  sha256sum "$historical/causal.cpp" "$historical/compile.sh" \
    run/build/causal.cpp docs/m8_full/gicp_exact_aabb.cpp \
    docs/m8_full/gicp_exact_aabb.hpp > run/build/source.sha256
  sed 's|"$m8_frozen/gicp.o"|"$root/docs/m8_full/gicp_exact_aabb.cpp"|' \
    "$historical/compile.sh" > run/build/compile_gicp_guard.sh
  bash run/build/compile_gicp_guard.sh "$PWD/run/build"
else
  sha256sum "$historical/causal.cpp" "$historical/compile.sh" \
    run/build/causal.cpp > run/build/source.sha256
  bash "$historical/compile.sh" "$PWD/run/build"
fi
