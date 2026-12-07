# ENWIDE 实际 ROS1 回放

编译独立 R2。此命令只读取已冻结的 R1 构建资源。

```bash
cd /home/jian/m1_r2_ws && python3 docs/m1_r2_pose_neighborhood_fidelity/build_r2.py /home/jian/m1_r1_ws/run/m1-build run/prototype
```

在终端一启动选定入口。分别指定 `mode:=OFF`（M0）、`mode:=M1`（M1-R1）、`mode:=R2_ADAPT`（M1-R2 自适应），或 `mode:=R2_FIXED`（M1-R2 固定）。

```bash
cd /home/jian/m1_r2_ws && source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="$PWD/docs/m1_r2_pose_neighborhood_fidelity/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && t12=/home/jian/p64_r3_q11_r5_t12_ws/run && map="$t12/enwide_survey_aided/target" && roslaunch m1_r2_replay r2.launch mode:=R2_ADAPT runner:="$PWD/run/prototype/causal" map:="$map/map.pcd" tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$t12/enwide_full_input_v2/anchor.tsv" ouster_metadata:="$t12/assets/os_enwide.json" output:="$PWD/run/ros_tunnel_$(date +%s)"
```

终端二按原始速率播放实际传感器包：

```bash
source /opt/ros/noetic/setup.bash && rosbag play --delay=1 --queue=100 --rate=1.0 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d_gyro_prefix33.bag
```

RViz 显示先验地图、当前原始扫描、选点和删除点、轨迹及保真检查文本，文本提供实际比例、预算及全点回退原因。正式定位由 ROS 消息送入实际 C++ NDT/UKF。可用隔离 ROS 主节点批量重跑三个入口，输出 [真实运行遥测](ROS1_RUNTIME_RESULTS.csv)：

```bash
cd /home/jian/m1_r2_ws && docs/m1_r2_pose_neighborhood_fidelity/run_ros.sh run/reproduced_ros
```
