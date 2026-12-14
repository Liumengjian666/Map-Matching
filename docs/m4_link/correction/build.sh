#!/bin/bash
set -eu
b=../../run2/build
mkdir -p "$b"
cp ~/m4_r8_ws/run/build/{driver.o,link,bridge.h} "$b/"
python3 correction/make.py
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c -I"$b" correction/observed.cpp -o "$b/mix.o"
env root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream bash "$b/link" "$b"
