#!/bin/bash
set -eu
cd /home/jian/m4_r6_ws
mkdir -p run/build
python3 docs/m4_r6/prepare.py
env root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream bash /home/jian/m8_final_ws/run/compile.sh run/build > run/build.log 2>&1
