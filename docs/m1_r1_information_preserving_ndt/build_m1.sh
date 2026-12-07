#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "$0")" && pwd)
out=$(realpath -m "${1:?output directory}")
source_frozen=${M1_FROZEN_BUILD:-/home/jian/p64_r3_q11_r5_t13_ws/run/final_build}
python3 "$d/integrate.py" "$source_frozen" "$out"
bash "$out/compiler.sh" "$out"
