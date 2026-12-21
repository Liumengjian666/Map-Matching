set -eu
b=../../run/build
author=/home/jian/shield1_mechanism_ws/run/install
src=/home/jian/m4_handoff_ws/run/BIEVR/BIEVR
ceres=/home/jian/m3_r2_ws/run/ceres_install
export LD_LIBRARY_PATH=$ceres/lib:$author/lib:/opt/ros/noetic/lib OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
opts=(-std=c++2a -fconcepts -O2 -DNDEBUG -I"$src/include" -I/usr/include/eigen3 -I"$ceres/include" -L"$author/lib" -Wl,-rpath,"$author/lib" -L"$ceres/lib" -Wl,-rpath,"$ceres/lib" -lbievr_lio -ltbb -lglog -lceres)
