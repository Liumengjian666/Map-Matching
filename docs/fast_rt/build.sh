set -eu
a=../../run/author
test "$(git -C "$a" rev-parse HEAD)" = 2bc274ed0b36d14a5c34ada5e1473d52aa1db0d2
test "$(git -C "$a/include/ikd-Tree" rev-parse HEAD)" = 3d115a41377243420a74fc15dd7cf7ef337730df
python3 generate.py
b=../../run/build
env -u LD_LIBRARY_PATH g++ -std=c++14 -O3 -fPIC -shared -fopenmp -DMP_EN -DMP_PROC_NUM=3 -DROOT_DIR='"./"' -I$b -I$a/include -I$HOME/fastlio_localization_ws/devel/include -I/opt/ros/noetic/include -I/usr/include/pcl-1.10 -I/usr/include/eigen3 "$b/core.cpp" "$a/include/ikd-Tree/ikd_Tree.cpp" -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lroscpp -lrostime -lrosconsole -lpcl_filters -lpcl_common -lpcl_kdtree -lpcl_search -o "$b/core.so"
