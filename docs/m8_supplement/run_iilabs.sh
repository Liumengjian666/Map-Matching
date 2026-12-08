#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
scope=${1:?use short, full, or sampling}
map=/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map
t11=/home/jian/p64_r3_q11_r5_t11_ws
mkdir -p run/baselines
case "$scope" in
  short|full)
    for arm in A GICP; do
      bash "$t11/docs/p64_r3_q11_r5_t11_independent_system_evaluation/run_case.sh" "$t11/run/build/causal" "run/iilabs_v2/$scope" "run/baselines/${scope}_$arm" "$map/map.pcd" "$map/normals.pcd" "$arm" X 0
    done;;
  sampling)
    runner=docs/p64_r3_q11_r5_t13_tunnel_failure_prevention/run_case.sh
    for arm in M8A M1 Random7 Random19 Random31 Voxel RMS; do
      seed=7
      case "$arm" in
        M8A) method=OFF;;
        M1) method=M1;;
        Random*) method=RANDOM; seed=${arm#Random};;
        Voxel) method=VOXEL_ONCE;;
        RMS) method=RMS;;
      esac
      M8_RMS_LAMBDA=0.00110413833 M1_METHOD="$method" M1_SEED="$seed" T13_RUNNER=/home/jian/m8_final_ws/run/causal bash "$runner" run/iilabs_v2/full "$map" "run/baselines/full_$arm" A
    done;;
  *) exit 2;;
esac
