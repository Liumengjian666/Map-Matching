#!/bin/bash
set -eu
mkdir -p ../../run/build
sed '/^int main(/,$d' ../m4_r6/causal.cpp > ../../run/build/causal.cpp
cat terminal.cpp >> ../../run/build/causal.cpp
env root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream bash /home/jian/m8_final_ws/run/compile.sh ../../run/build
