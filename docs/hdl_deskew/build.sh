set -e
r=$HOME/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime
mkdir -p ../../run
env -u LD_LIBRARY_PATH g++ -Wl,--allow-shlib-undefined -fno-access-control -O3 -DNDEBUG -std=c++17 -fopenmp -I$r/src/hdl_localization/include -I$r/src/ndt_omp/include -I/opt/ros/noetic/include -I/usr/include/pcl-1.10 -I/usr/include/eigen3 hdl.cpp -L$r/devel/lib -L/opt/ros/noetic/lib -Wl,-rpath,$r/devel/lib:/opt/ros/noetic/lib -lhdl_localization_nodelet -lndt_omp -lroscpp -lrostime -lpcl_io -lpcl_filters -lpcl_registration -lpcl_common -lpcl_kdtree -lpcl_search -o ../../run/hdl
