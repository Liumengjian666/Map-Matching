# ENWIDE 原速 ROS1 回放

工作区为 `/home/jian/m3_r1_ws`。如下入口使用已经 gyro 补偿并转换到 IMU 的 ENWIDE 官方前缀资产，桥接节点保持冻结 T12 的点云格式和插值规则。独立终端回放真实点云及 IMU。

终端一，启用只读 M2 与 M3。参数 `m3_enable:=0` 运行相同 M2 基准。两个诊断都关闭时指定 `enable:=0 m3_enable:=0`。再次运行时使用新的 output 目录。

```bash
source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="/home/jian/m3_r1_ws/docs/m3_r1_stable_micro_geometry/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && roslaunch m3_r1_replay m3.launch runner:=/home/jian/m3_r1_ws/run/build_verified/causal patches:=/home/jian/m3_r1_ws/run/map_ring/structures.pcd map:=/home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/target/map.pcd tile:=/home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/target/normals.pcd cache:=/home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/target/legacy_cache anchor:=/home/jian/p64_r3_q11_r5_t12_ws/run/enwide_full_input_v2/anchor.tsv ouster_metadata:=/home/jian/p64_r3_q11_r5_t12_ws/run/assets/os_enwide.json output:=/home/jian/m3_r1_ws/run/user_replay m3_enable:=1
```

终端二，保持与终端一相同 ROS master。

```bash
source /opt/ros/noetic/setup.bash && rosbag play --delay=1 --queue=100 --rate=1.0 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d_gyro_prefix33.bag
```

RViz 蓝色为重复性得到支持的基础表面，绿色为通过冻结验证的微小差异结构，紫色为未知。绿色主题在无可认证结构时继续发布同时间戳空云。平移与旋转弱空间、固定地图、实时扫描和 UKF 轨迹按话题显示。以 RUNTIME_RESULTS.csv实测帧率、延迟与积压为准。

完整关联输入、预处理、CPU 固定、M3 开关配对由 `run_ros.sh` 提供。ROS1 回放消耗独立工作区中的临时文件，不使用预生成定位轨迹。
