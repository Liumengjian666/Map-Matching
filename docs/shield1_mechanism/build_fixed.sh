#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
ndt=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime
ceres=/home/jian/m3_r2_ws/run/ceres_install
g++ -std=c++2a -fconcepts -DMODE_LPP -O1 -DNDEBUG -fopenmp -I"$root/run/install/include" -I/home/jian/m2_r1_ws/docs/m2_r1_reliable_degeneracy -I"$ndt/src/ndt_omp/include" -I"$ndt/src/ndt_omp/include/pclomp" -I/usr/include/eigen3 -I/usr/include/pcl-1.10 "$root/docs/shield1_mechanism/fixed_map.cpp" -L"$root/run/install/lib" -Wl,-rpath,"$root/run/install/lib" -Wl,-rpath-link,"$ceres/lib" -lbievr_lio -L"$ndt/devel/lib" -Wl,-rpath,"$ndt/devel/lib" -lndt_omp -lpcl_registration -lpcl_filters -lpcl_search -lpcl_kdtree -lpcl_common -ltbb -lglog -o "$root/run/fixed_map"
