#!/bin/bash
set -euo pipefail
cd ../../run
for d in east west turn Slippage FusionPortable Boreas; do
 test ! -e "$d.out"
 /usr/bin/time -v -o "$d.time" env LC_ALL=C OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 build/causal "$d.in" >"$d.out" 2>"$d.log"
 test "$(grep -c '^R7 ' "$d.out")" -eq "$(($(wc -l < "$d.in")-1))"
 echo "$d done"
done
