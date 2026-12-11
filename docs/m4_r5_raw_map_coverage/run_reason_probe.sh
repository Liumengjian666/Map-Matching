#!/usr/bin/env bash
set -euo pipefail
cd /home/jian/m4_r5_raw_map_ws
mkdir -p run/reason_probe
LD_LIBRARY_PATH="/opt/ros/noetic/lib:/home/jian/m3_r2_ws/run/ceres_install/lib:/home/jian/shield1_mechanism_ws/run/install/lib:/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime/devel/lib:/home/jian/m4_surface_ws/run/vgicp_build/devel/lib" OMP_NUM_THREADS=8 U_SUPPORT_DIR="$PWD/run/reason_probe" U_REFERENCE_FIXTURE=/home/jian/m4_exclusive_ws/run/support/reference.tsv run/probe/exclusive_probe /home/jian/shield1_mechanism_ws/run/shield1_cached.bag /home/jian/shield1_mechanism_ws/run/fixed/prior_ndt_15cm.pcd /home/jian/shield1_mechanism_ws/run/fixed/prior_bievr_observed.bin /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/m4_handoff_ws/run/short/handoff.txt "$PWD/run/reason_probe" F 2624 8 > "$PWD/run/reason_probe/run.log" 2>&1
