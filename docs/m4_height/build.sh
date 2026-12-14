#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
python3 docs/m3_frozen_map_closure/adapt_runner.py
python3 docs/m2_r2_native/adapt.py
python3 docs/m2_r2_native/instrument.py
python3 docs/m4_split/dense.py
python3 docs/m4_split/attach.py
python3 docs/m4_height/adapt.py
surface=/home/jian/m4_surface_ws
author=/home/jian/shield1_mechanism_ws/run/install
ceres=/home/jian/m3_r2_ws/run/ceres_install
tracker=/home/jian/m3_r2_ws/run/adapter
rt=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime
upstream=$surface/run/BIEVR
includes=(-Irun -Idocs/m4_split -Idocs/m2_r2_native -Idocs/m3_frozen_map_closure -I"$surface/docs/m4_surface_ndt" -I"$upstream/BIEVR/include" -I"$upstream/interfaces/ros_common/include" -I/home/jian/fastlio_localization_ws/devel/include -I/usr/include/eigen3 -I/opt/ros/noetic/include -I"$ceres/include" -I"$surface/run/tracker" -I"$tracker" -I"$rt/src/hdl_localization/include" -I"$rt/src/ndt_omp/include" -I/home/jian/m2_r1_ws/docs/m2_r1_reliable_degeneracy -I/usr/include/pcl-1.10 -I"$surface/run/fast_gicp/include")
libs=(-L"$author/lib" -Wl,-rpath,"$author/lib" -Wl,-rpath-link,"$ceres/lib" -lbievr_lio -L"$ceres/lib" -Wl,-rpath,"$ceres/lib" -lceres -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lroscpp -lrosbag -lrosbag_storage -lrosconsole -lrostime -lcpp_common -lroscpp_serialization -ltbb -lglog -lyaml-cpp -L"$rt/devel/lib" -Wl,-rpath,"$rt/devel/lib" -lndt_omp -L"$surface/run/vgicp_build/devel/lib" -Wl,-rpath,"$surface/run/vgicp_build/devel/lib" -lfast_gicp -lpcl_registration -lpcl_filters -lpcl_search -lpcl_kdtree -lpcl_common)
g++ -std=c++2a -fconcepts -O3 -DNDEBUG -DMODE_LPP "${includes[@]}" -c run/observed_optimizer.cpp -o run/observed_optimizer.o
g++ -std=c++2a -fconcepts -O1 -DNDEBUG -DMODE_LPP -DBIEVR_WITH_LIVOX -fopenmp "${includes[@]}" run/closure_localizer.cpp run/observed_optimizer.o "$surface/docs/m4_surface_ndt/surface.cpp" "$surface/docs/m4_state_handoff/tracker_import.cpp" "$tracker/tracker.o" "${libs[@]}" -o run/joint_probe
