#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
g++ -std=c++17 -O1 -I/usr/include/eigen3 -I/home/jian/m3_r2_ws/run/adapter docs/m5_motion/test_projection.cpp -o run/test_projection
run/test_projection
