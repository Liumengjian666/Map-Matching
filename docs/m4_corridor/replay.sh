#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
dest=../../run
data=/home/jian/m8_full_ws/run/fp_complete
map=/home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd
case "$1" in
zero) shifts=0;;
test) test -f "$dest/verified";shifts='1 -1';;
*) exit 2;;
esac
for shift in $shifts;do
 for alg in H0c H1c A;do
  out=$dest/${alg}_$shift
  test ! -e "$out"
  echo "$out"
  /usr/bin/time -v -o "$out.time" env -u R9_AUDIT -u R9_LEGACY -u R9_SEED_ONLY LC_ALL=C OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 $dest/build/causal "$data" "$map" "$alg" "$shift" "$out" >"$out.log" 2>&1
 done
done
