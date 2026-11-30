# 实际命令和复现入口

工作区为 `/home/jian/p64_r3_q11_r4_ws`。起点为 `13afe5130c2771741b4a50da97e046310bf68f28`。以下命令依赖既有公开资产、ROS Noetic、NDT_OMP 和冻结 Q10-B 构建对象。运行输出留在 `run/r4`。ROS1 入口处理当次播放的真实传感器消息。

## 构建及局部图

```bash
cd /home/jian/p64_r3_q11_r4_ws && bash docs/p64_r3_q11_r4_map_guided_fine_geometry/build.sh run/r4/build
cd /home/jian/p64_r3_q11_r4_ws && OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r4_map_guided_fine_geometry/make_tiles.py /home/jian/p64_r3_q10_ws/run/r1/full_map/products/local.xyzf run/r4/tiles
cd /home/jian/p64_r3_q11_r4_ws && OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r4_map_guided_fine_geometry/refit_tiles.py /home/jian/p64_r3_q10_ws/run/r1/full_map/products/local.xyzf run/r4/tiles_refit run/r4/tiles
```

## 回放、固定候选和缓存检查

```bash
cd /home/jian/p64_r3_q11_r4_ws && bash docs/p64_r3_q11_r4_map_guided_fine_geometry/replay.sh run/r4
cd /home/jian/p64_r3_q11_r4_ws && bash docs/p64_r3_q11_r4_map_guided_fine_geometry/refit_replay.sh run/r4
cd /home/jian/p64_r3_q11_r4_ws && bash docs/p64_r3_q11_r4_map_guided_fine_geometry/quota_replay.sh run/r4
cd /home/jian/p64_r3_q11_r4_ws && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r4_map_guided_fine_geometry/fixed.py run/r4
cd /home/jian/p64_r3_q11_r4_ws && OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r4_map_guided_fine_geometry/make_tiles.py /home/jian/p64_r3_q10_ws/run/r1/full_map/products/local.xyzf run/r4/tiles_exact
cd /home/jian/p64_r3_q11_r4_ws && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r4_map_guided_fine_geometry/confirm.py run/r4
cd /home/jian/p64_r3_q11_r4_ws && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r4_map_guided_fine_geometry/diagnostic.py run/r4
cd /home/jian/p64_r3_q11_r4_ws && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r4_map_guided_fine_geometry/cache_speed.py run/r4
cd /home/jian/p64_r3_q10_ws && OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0 run/q10b/build_control_retry/trace run/r1/qualified/input_full run/r1/full_map/products/map.pcd /home/jian/p64_r3_q11_r4_ws/run/r4/full_ICP Q10B_ICP_CONTROL -1 20 S3 docs/p64_r3_q10_b_real_failure_fine_geometry/continuous_geometry.py
cd /home/jian/p64_r3_q11_r4_ws/docs/p64_r3_q11_r4_map_guided_fine_geometry && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 summarize.py ../../run/r4 .
cd /home/jian/p64_r3_q11_r4_ws && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r4_map_guided_fine_geometry/archive_evidence.py
```

## ROS1 真实回放

两个终端使用同一 ROS Master。图形复现将入口中的 `rviz:=false` 改为 `rviz:=true`。实测 headless 回放接收100帧。ROS1 开关启动冻结定位后端和持久 worker，公开录包包含 `/velodyne_points` 和 `/gpsimu_driver/imu_data`。Path、TF、当前扫描、地图、候选、强方向点、细结构对应与去冗余话题在回放进程内产生。须使用单独的新输出路径保存新增运行。

```bash
cd /home/jian/p64_r3_q11_r4_ws && source /opt/ros/noetic/setup.bash && ROS_MASTER_URI=http://localhost:11331 ROS_PACKAGE_PATH="$PWD/docs/p64_r3_q11_r4_map_guided_fine_geometry/ros1:${ROS_PACKAGE_PATH:-}" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 roslaunch "$PWD/docs/p64_r3_q11_r4_map_guided_fine_geometry/ros1/r4.launch" runner:="$PWD/run/r4/build/causal" map:=/home/jian/p64_r3_q10_ws/run/r1/full_map/products/map.pcd cache:="$PWD/run/r4/tiles_refit" anchor:=/home/jian/p64_r3_q10_ws/run/r1/qualified/input100/anchor.tsv output:="$PWD/run/r4/replay_user" finish_after_scans:=100 rviz:=false
source /opt/ros/noetic/setup.bash && ROS_MASTER_URI=http://localhost:11331 rosbag play --clock -r 0.5 /home/jian/p64_r3_q10_ws/run/q10b/sensor100.bag
source /opt/ros/noetic/setup.bash && ROS_MASTER_URI=http://localhost:11331 rostopic list
source /opt/ros/noetic/setup.bash && ROS_MASTER_URI=http://localhost:11331 rostopic echo -n 1 /r4_live/trajectory/header
```
