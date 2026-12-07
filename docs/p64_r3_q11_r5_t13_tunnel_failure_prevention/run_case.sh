#!/usr/bin/env bash
set -euo pipefail
input=$(realpath "$1")
map=$(realpath "$2")
out=$(realpath -m "$3")
arm=${4:-A}
fork=${5:--1}
method=${6:-NONE}
work=$(cd "$(dirname "$0")/../.." && pwd)
runner="${T13_RUNNER:-$work/run/build/causal}"
mode=T5_A
screen=B0
risk=C0
variant=D0
case "$arm" in
 A) ;;
 T10) mode=T5_D; screen=B2; risk=C2; variant=E0;;
 K) mode=T5_K;;
 P) mode=T5_D; screen=B2; risk=C2; variant=E0;;
 *) exit 2;;
esac
/usr/bin/time -v -o "$out.time.txt" env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 T13_POLICY="$arm" T13_TRACE="${T13_TRACE:-0}" T13_FORK_SECONDS="$fork" T13_FORK_MODE="$method" T9_VARIANT="$variant" T10_SCREEN="$screen" T10_RISK="$risk" T10_PROFILE=E0 T10_LIGHT_DIAGNOSTICS=1 T5_DELTA="${T13_OFFSET:-0}" T5_WARMUP="${T13_WARMUP:-0}" T3_FINE_TILE="$map/normals.pcd" "$runner" "$input" "$map/map.pcd" "$out" "$mode" -1 8 S3 "$map/normals.pcd" >"$out.stdout.log" 2>"$out.stderr.log"
