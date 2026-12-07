# 实际 T13 ROS1 验收

使用官方 TunnelD 的实际点云和 IMU 生成的 T12 标准化录包。主算法从传感消息实时计算，参考 Path 仅供 RViz 显示，条件性地置于地图坐标系，未参与原型输入。实测原速回放输出 329 帧，状态矩阵逐帧与 C++ 核心相同；实际发生三次原型降权。启用 RViz 时输出约 3.14 Hz，最大积压 243 帧。10 Hz 实时部署未通过。

终端一，启动原型并显示地图、当前扫描、定位 Path、条件参考、弱轴及探测状态：

```bash
cd /home/jian/p64_r3_q11_r5_t13_ws && source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && t12=/home/jian/p64_r3_q11_r5_t12_ws/run && map="$t12/enwide_survey_aided/target" && roslaunch "$PWD/docs/p64_r3_q11_r5_t13_tunnel_failure_prevention/ros1/t13.launch" runner:="$PWD/run/prototype/causal" map:="$map/map.pcd" tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$PWD/run/prefix/anchor.tsv" ouster_metadata:="$t12/assets/os_enwide.json" output:="$PWD/run/rviz_$(date +%s)" reference:="$PWD/run/reference_conditional_visual_only.tum"
```

终端二，原速回放真实传感器：

```bash
source /opt/ros/noetic/setup.bash && rosbag play --delay=1 --queue=100 --rate=1.0 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d_gyro_prefix33.bag
```

[实际帧数、状态一致性和积压](EXPERIMENT_RECEIPT.json)
