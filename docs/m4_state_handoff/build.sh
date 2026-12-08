#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
root=$PWD
docs=$root/docs/m4_state_handoff
author=/home/jian/shield1_mechanism_ws/run/install
ceres=/home/jian/m3_r2_ws/run/ceres_install
upstream=$root/run/BIEVR
tracker=/home/jian/m3_r2_ws/run/adapter
rt=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime
includes=(-I"$docs" -I"$upstream/BIEVR/include" -I"$upstream/interfaces/ros_common/include" -I/home/jian/fastlio_localization_ws/devel/include -I/usr/include/eigen3 -I/opt/ros/noetic/include -I"$ceres/include")
libs=(-L"$author/lib" -Wl,-rpath,"$author/lib" -Wl,-rpath-link,"$ceres/lib" -lbievr_lio -L"$ceres/lib" -Wl,-rpath,"$ceres/lib" -lceres -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lroscpp -lrosbag -lrosbag_storage -lrosconsole -lrostime -lcpp_common -lroscpp_serialization -ltbb -lglog -lyaml-cpp)
if [[ ${1:-author} == author ]]; then
  g++ -std=c++2a -fconcepts -O2 -DNDEBUG -DBIEVR_WITH_LIVOX "${includes[@]}" "$upstream/BIEVR/src/pipeline.cpp" "$docs/author_bag.cpp" "${libs[@]}" -o run/author_handoff
else
  g++ -std=c++2a -fconcepts -O1 -DNDEBUG -DMODE_LPP -DBIEVR_WITH_LIVOX -fopenmp "${includes[@]}" -I"$root/run/tracker" -I"$tracker" -I"$rt/src/hdl_localization/include" -I"$rt/src/ndt_omp/include" -I/home/jian/m2_r1_ws/docs/m2_r1_reliable_degeneracy -I/usr/include/pcl-1.10 "$docs/localizer.cpp" "$docs/tracker_import.cpp" "$tracker/tracker.o" "${libs[@]}" -L"$rt/devel/lib" -Wl,-rpath,"$rt/devel/lib" -lndt_omp -lpcl_registration -lpcl_filters -lpcl_search -lpcl_kdtree -lpcl_common -o run/ukf_handoff
fi
