#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
inc=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime/src/ndt_omp/include
g++ -std=c++2a -fconcepts -O1 -Irun/BIEVR/BIEVR/include -I"$inc" -I/usr/include/eigen3 -I/usr/include/pcl-1.10 docs/m4_surface_ndt/test_surface.cpp -ltbb -o run/test_surface
run/test_surface >docs/m4_surface_ndt/JACOBIAN_VALIDATION.csv
