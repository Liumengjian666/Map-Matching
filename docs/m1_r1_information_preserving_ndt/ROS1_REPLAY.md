# 使用真实 TunnelD 数据复现 M0 和 M1

先构建独立算法。可复用 T13 已构建目录，通过 `M1_FROZEN_BUILD` 指定。固定地图、标定、回放格式使用前序冻结公共资产。

```bash
cd /home/jian/m1_r1_ws && docs/m1_r1_information_preserving_ndt/build_m1.sh run/m1-build
```

终端一，M1。RViz 显示真实固定先验地图、实时扫描、保留点、删除点、实时 Path 以及当帧保留率和信息保持质量。

```bash
cd /home/jian/m1_r1_ws && source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="$PWD/docs/m1_r1_information_preserving_ndt/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && t12=/home/jian/p64_r3_q11_r5_t12_ws/run && map="$t12/enwide_survey_aided/target" && roslaunch m1_r1_replay m1.launch mode:=M1 runner:="$PWD/run/m1-build/causal" map:="$map/map.pcd" tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$t12/enwide_full_input_v2/anchor.tsv" ouster_metadata:="$t12/assets/os_enwide.json" output:="$PWD/run/ros_m1_$(date +%s)"
```

终端一的独立 M0 入口，触发原生完整扫描。

```bash
cd /home/jian/m1_r1_ws && source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="$PWD/docs/m1_r1_information_preserving_ndt/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && t12=/home/jian/p64_r3_q11_r5_t12_ws/run && map="$t12/enwide_survey_aided/target" && roslaunch m1_r1_replay m1.launch mode:=OFF runner:="$PWD/run/m1-build/causal" map:="$map/map.pcd" tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$t12/enwide_full_input_v2/anchor.tsv" ouster_metadata:="$t12/assets/os_enwide.json" output:="$PWD/run/ros_m0_$(date +%s)"
```

终端二，原速真实回放。录包含官方 TunnelD 数据的 T12 冻结陀螺补偿格式及真实同步 IMU。

```bash
source /opt/ros/noetic/setup.bash && rosbag play --delay=1 --queue=100 --rate=1.0 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d_gyro_prefix33.bag
```

两种方式都对真实传感器消息实时计算。位姿及时间均来自 C++ 原生目标和 UKF。查看 [回放实测](ROS1_RUNTIME_RESULTS.csv)；10 Hz 部署依据输入输出、积压和时标延迟单独判断。
