#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
ceres=/home/jian/m3_r2_ws/run/ceres_install/lib/cmake/Ceres
common=/home/jian/m3_r2_ws/run/bievr_install/lib/cmake/bievr_ros_common
livox=/home/jian/fastlio_localization_ws/devel/share/livox_ros_driver/cmake
if [[ ! -d run/BIEVR/BIEVR ]]; then
  mkdir -p run
  git clone https://github.com/ethz-asl/BIEVR-LIO.git run/BIEVR
  git -C run/BIEVR checkout --detach ccb78282786c3e191e7bb8a8069f751b42ef759e
  git -C run/BIEVR apply --unidiff-zero "$PWD/docs/shield1_mechanism/author_instrumentation.patch"
fi
cmake -S run/BIEVR/BIEVR -B run/build-core -DCMAKE_BUILD_TYPE=Release -DCeres_DIR="$ceres" -DCMAKE_INSTALL_PREFIX="$PWD/run/install"
cmake --build run/build-core -j 5
cmake --install run/build-core
source /opt/ros/noetic/setup.bash
cmake -S run/BIEVR/interfaces/ros1 -B run/build-ros -DCMAKE_BUILD_TYPE=Release -Dbievr_lio_DIR="$PWD/run/install/lib/cmake/bievr_lio" -Dbievr_ros_common_DIR="$common" -DCeres_DIR="$ceres" -Dlivox_ros_driver_DIR="$livox" -DPYTHON_EXECUTABLE=/usr/bin/python3
cmake --build run/build-ros --target process_bag -j 4
