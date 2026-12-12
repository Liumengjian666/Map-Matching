#!/bin/bash
set -euo pipefail
cd ../../run
stage=$1
for ds in FusionPortable east west turn Slippage Boreas;do
 map=/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd
 case "$ds" in
 Boreas) input=/media/jian/HIKVISION/M8_Boreas_Full/replay; map=$input/map.pcd; count=8866;;
 FusionPortable) input=/home/jian/m8_full_ws/run/fp_complete; map=/home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd; count=5726;;
 Slippage) input=/home/jian/m8_supplement_ws/run/iilabs_v2/full; count=910;;
 *) input=/home/jian/p64_r3_q11_r5_t11_ws/run/assets/$ds/full; count=$(wc -l < "$input/scans.tsv");;
 esac
 case "$stage" in
 fixed) [[ $ds != Slippage ]] || continue; input=$ds.in; count=-1;;
 smoke) [[ $ds =~ ^(FusionPortable|east|Boreas)$ ]] || continue; count=10;;
 full) test -f qualified;;
 *) exit 2;;
 esac
 mkdir -p "$stage/$ds"
 for arm in H0 H1;do
  out="$stage/$ds/$arm"
  test ! -e "$out"
  echo "$(date -Iseconds) $out"
  /usr/bin/time -v -o "$out.time" env LC_ALL=C OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 build/causal "$input" "$map" "$out" "$arm" "$count" >"$out.log" 2>&1
 done
done
