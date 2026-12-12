#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
input=$(realpath "$1")
map=$(realpath "$2")
out=$(realpath -m "$3")
arm=$4
count=$5
mode=T5_A
method=OFF
seed=7
case "$arm" in
  A|B|C|D) ;;
  GICP) mode=T5_I;;
  M1) method=M1;;
  random7|random19|random31) method=RANDOM; seed=${arm#random};;
  voxel) method=VOXEL_ONCE;;
  RMS) method=RMS;;
  *) exit 2;;
esac
mkdir -p "$(dirname "$out")"
test ! -e "$out"
LC_ALL=C /usr/bin/time -v -o "$out.time.txt" env SCALE_ARM="$arm" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1   LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0   T13_POLICY=A T13_TRACE=0 T13_FORK_SECONDS=-1 T13_FORK_MODE=NONE   T9_VARIANT=D0 T10_SCREEN=B0 T10_RISK=C0 T10_PROFILE=E0 T10_LIGHT_DIAGNOSTICS=1   T5_DELTA=0 T5_WARMUP=0 M1_VISUAL=0 M1_METHOD="$method" M1_FRACTION=0.5 M1_SEED="$seed" M8_RMS_LAMBDA=0.00110413833   M8_FULL_SCAN_COUNT="$count" M8_INPUT_WAIT_S="${M8_INPUT_WAIT_S:-0}"   run/build/causal "$input" "$map" "$out" "$mode" -1 8 S3 "$map"   >"$out.stdout.log" 2>"$out.stderr.log"
