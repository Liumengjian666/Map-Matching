#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OMP_NUM_THREADS=8
unset M2_NATIVE_ON M2_SUPPORT_AUDIT M2_REFERENCE_FIXTURE REP_IDS
data=/home/jian/shield1_mechanism_ws/run
exe=run/native_probe
phase=$1
case "$phase" in
fixed) modes=X; sets=shield; count=200;;
smoke) test -f run/fixed.pass; modes=C; sets=shield; count=20;;
main) test -f run/smoke.pass; modes="A B C"; sets="shield iilabs"; count=200;;
*) exit 2;;
esac
for ds in $sets;do
 for mode in $modes;do
  dest=run/$phase/$ds/$mode
  test ! -e "$dest"
  mkdir -p "$dest"
  export REP_MODE=$mode REP_LOG=$dest/changes.csv REP_FIXED=$dest/fixed.csv
  if [[ $mode != A ]]; then export M2_NATIVE_ON=1;else unset M2_NATIVE_ON;fi
  if [[ $phase == fixed ]];then export REP_IDS=$dest/ids.csv;fi
  if [[ $ds == shield ]];then
    args=("$data/shield1_cached.bag" "$data/fixed/prior_ndt_15cm.pcd" "$data/fixed/prior_bievr_observed.bin" /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/m4_handoff_ws/run/short/handoff.txt "$dest" F "$count" 8)
  else
    args=(iilabs /home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd /home/jian/m4_surface_ws/run/normal/diff_points.bin /home/jian/p64_r3_q11_r5_t11_ws/run/assets "$dest")
  fi
  echo "$dest"
  /usr/bin/time -v -o "$dest/resource.txt" "$exe" "${args[@]}" >"$dest/run.log" 2>&1
 done
done
