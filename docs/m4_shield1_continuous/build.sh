#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
rt=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime
author=/home/jian/shield1_mechanism_ws/run/install
ceres=/home/jian/m3_r2_ws/run/ceres_install
tracker=/home/jian/m3_r2_ws/run/adapter
inc=("$root/run/BIEVR/BIEVR/include" "$root/run/BIEVR/interfaces/ros_common/include" "$tracker" "$rt/src/ndt_omp/include" /home/jian/fastlio_localization_ws/devel/include /home/jian/m2_r1_ws/docs/m2_r1_reliable_degeneracy /usr/include/pcl-1.10 /usr/include/eigen3 /opt/ros/noetic/include)
includes=()
for path in "${inc[@]}"; do includes+=("-I$path"); done
g++ -std=c++2a -fconcepts -O1 -DNDEBUG -DMODE_LPP -DBIEVR_WITH_LIVOX -fopenmp "${includes[@]}" "$root/docs/m4_shield1_continuous/localizer.cpp" "$tracker/tracker.o" -L"$author/lib" -Wl,-rpath,"$author/lib" -Wl,-rpath-link,"$ceres/lib" -lbievr_lio -L"$rt/devel/lib" -Wl,-rpath,"$rt/devel/lib" -lndt_omp -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lroscpp -lrosbag -lrosbag_storage -lrosconsole -lrostime -lcpp_common -lroscpp_serialization -lpcl_registration -lpcl_filters -lpcl_search -lpcl_kdtree -lpcl_common -ltbb -lglog -o "$root/run/localizer.next"
mv "$root/run/localizer.next" "$root/run/localizer"
