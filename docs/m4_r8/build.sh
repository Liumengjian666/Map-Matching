#!/bin/bash
set -eu
b=../../run/build
mkdir -p "$b"
p=../m4_r6/causal.cpp
{ head -163 "$p"; cat entry.inc; sed -n '223,228p;267,268p;308,309p;323,326p' "$p"; cat loop.inc; } > "$b/causal.cpp"
cp bridge.h "$b"
sed 's|"$out/causal.cpp"|"$out/driver.o" "$out/mix.o"|' ~/m8_final_ws/run/compile.sh > "$b/link"
sed -E 's@ "\$out/driver.o".*@ -c "$out/causal.cpp" -o "$out/driver.o"@' "$b/link" > "$b/compile"
env root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream bash "$b/compile" "$b"
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c mix.cpp -o "$b/mix.o"
env root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream bash "$b/link" "$b"
