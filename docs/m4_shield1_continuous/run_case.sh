#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
previous=/home/jian/shield1_mechanism_ws/run
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
case=$1
arms=$2
frames=$3
if [[ ! -s "$root/run/centroids.bin" ]]; then
  "$root/run/localizer" centroids "$previous/prefix/capture.bin" "$root/run/centroids.tmp"
  mv "$root/run/centroids.tmp" "$root/run/centroids.bin"
fi
mkdir -p "$root/run/$case"
exec /usr/bin/time -v -o "$root/run/$case/wall.txt" taskset -c 4-11 "$root/run/localizer" "$previous/shield1_cached.bag" "$previous/fixed/prior_ndt_15cm.pcd" "$previous/fixed/prior_bievr_observed.bin" "$root/run/centroids.bin" "$root/run/anchor.txt" "$root/run/$case" "$arms" "$frames" 4
