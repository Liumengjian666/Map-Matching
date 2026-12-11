#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
export OMP_NUM_THREADS=8
asset=/home/jian/shield1_mechanism_ws/run
diff=/home/jian/m4_surface_ws/run/normal/diff_points.bin
raster="$asset/fixed/prior_bievr_observed.bin"
centroids=/home/jian/m4_shield1_ws/run/centroids.bin
case "$1" in
  build_shield) /usr/bin/time -v run/cdma build_shield "$raster" "$centroids" "$asset/prefix/capture.bin" run/attrs_shield ;;
  build_iilabs) /usr/bin/time -v run/cdma build_iilabs "$diff" run/attrs_iilabs ;;
  shield)
    mkdir -p run/shield
    CDMA_ATTRIBUTES=run/attrs_shield /usr/bin/time -v -o run/shield/resources.txt run/cdma "$asset/shield1_cached.bag" "$asset/fixed/prior_ndt_15cm.pcd" "$raster" "$centroids" /home/jian/m4_handoff_ws/run/short/handoff.txt run/shield F 2606 8 ;;
  iilabs)
    mkdir -p run/iilabs
    CDMA_ATTRIBUTES=run/attrs_iilabs /usr/bin/time -v -o run/iilabs/resources.txt run/cdma iilabs /home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd "$diff" /home/jian/p64_r3_q11_r5_t11_ws/run/assets run/iilabs ;;
  *) exit 2 ;;
esac
