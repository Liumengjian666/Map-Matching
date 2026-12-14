#!/bin/bash
set -euo pipefail
b=../../run/build
mkdir -p "$b"
{ head -192 ../m4_r6/causal.cpp; head -9 ../m4_r8/entry.inc; cat driver.inc; } > "$b/causal.cpp"
cp ../m4_r8/bridge.h "$b/"
cp ~/m4_r8_ws/run/build/{compile,link} "$b/"
cmp ../m4_r9/mix9.cpp ~/m4_r9_ws/run/build/mix9.cpp
cp ~/m4_r9_ws/run/build/mix.o "$b/"
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,causal,driver.o,mix.o,compile,link} "$m8_frozen/tracker.o" >BUILD.sha256
