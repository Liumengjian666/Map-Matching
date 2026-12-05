#!/usr/bin/env bash
set -euo pipefail
runner=$(realpath "$1")
input=$(realpath "$2")
out=$(realpath -m "$3")
target=$(realpath "$4")
tile=$(realpath "$5")
arm=$6; axis=$7; offset=$8
mode=T5_D; variant=E0; screen=B0; risk=C0
case "$arm" in
  A) mode=T5_A; variant=D0;;
  ICP) mode=T5_B; variant=D0;;
  GICP) mode=T5_I; variant=D0;;
  MRNDT) mode=T5_C; variant=C6;;
  D0) variant=D0;;
  E0) ;;
  T10) screen=B2; risk=C2;;
  *) exit 2;;
esac
mkdir -p "$(dirname "$out")"
exec 9>"$out.lock"
flock 9
if [ -f "$out.time.txt" ] && grep -q "Exit status: 0" "$out.time.txt"; then exit 0; fi
 /usr/bin/time -v -o "$out.time.txt" env T9_VARIANT="$variant" T10_SCREEN="$screen" T10_RISK="$risk" T10_PROFILE=E0 T10_LIGHT_DIAGNOSTICS=1 \
 T11_INJECTION_AXIS="$axis" T5_WARMUP="${T11_WARMUP:-0}" T5_INJECTION=STATE T5_DELTA="$offset" T3_FINE_TILE="$tile" \
 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 \
 "$runner" "$input" "$target" "$out" "$mode" -1 8 S3 "$tile" >"$out.stdout.log" 2>"$out.stderr.log"
