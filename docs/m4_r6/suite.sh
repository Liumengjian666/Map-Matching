#!/bin/bash
set -eu
cd /home/jian/m4_r6_ws
for ds in Boreas FusionPortable east west turn Slippage; do
 map=/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd
 case "$ds" in
 Boreas) input=/media/jian/HIKVISION/M8_Boreas_Full/replay; map=$input/map.pcd; count=8866;;
 FusionPortable) input=/home/jian/m8_full_ws/run/fp_complete; map=/home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd; count=5726;;
 Slippage) input=/home/jian/m8_supplement_ws/run/iilabs_v2/full; count=910;;
 *) input=/home/jian/p64_r3_q11_r5_t11_ws/run/assets/$ds/full; count=$(wc -l < "$input/scans.tsv");;
 esac
 for arm in "$@"; do
  output="$PWD/run/$ds/$arm"
  if [[ -e $output ]]; then
    grep -q 'Exit status: 0' "$output.time.txt"
    continue
  fi
  echo "$ds $arm"
  bash docs/m4_r6/run.sh "$input" "$map" "$output" "$arm" "$count"
 done
done
