# ROS1 回放

在独立 T12 工作区使用冻结 T11 编译产物，T10 模式选项直接传入 B2+C2+E0。支持 `method:=A`、`GICP`、`D0`、`E0`、`T10`。ROS 桥只按官方 Ouster 元数据把实际扫描点转换到 IMU 系。地图 Path、当前扫描、弱轴、风险、候选和恢复事件复用继承的 RViz 配置，不回放预计算的定位轨迹。

实测 A 以 0.5×、GICP 以 1.0× 从两趟走航构成的工程数据各处理 10/10 帧。话题已实际注册，地图、扫描与实时轨迹使用 ROS1 传输。这组短前缀测试关闭 GUI。以下另有完整原生回放和实际 T10 RViz 困难诊断。D0、E0 使用同一 launch 参数表，未额外重复 ROS1 全段。

终端一，验证真实消息路径并打开 RViz：

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="$PWD/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && roslaunch "$PWD/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1/enwide.launch" method:=A runner:=/home/jian/p64_r3_q11_r5_t11_ws/run/build/causal map:="$PWD/run/enwide_smoke_v2/map.pcd" tile:="$PWD/run/enwide_smoke_v2/normals.pcd" cache:="$PWD/run/enwide_smoke_v2/legacy_cache" anchor:="$PWD/run/enwide_smoke_v2/anchor.tsv" ouster_metadata:="$PWD/run/assets/os_enwide.json" output:="$PWD/run/rviz_a_$(date +%s)" finish_after_scans:=10 rviz:=true
```

终端二，发布真实公共数据的实测预览片段：

```bash
source /opt/ros/noetic/setup.bash && rosbag play --delay=1 --queue=100 --rate=0.5 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/d_head.bag
```

此入口的 RViz 配置已连到对应话题。完整输入、RViz 实际订阅及探测记录见下文。

## 完整输入与同协议回放

`tunnel_d_gyro_normalized.bag` 由官方原始录包生成，含 1,189 条真扫描与 11,858 条 IMU。只进行了外参、点时标和输入级角运动补偿。这个包的点坐标已在 IMU 系，使用 `lidar_topic:=/ouster/points_imu normalized_input:=true` 以避免再次应用外参。条件性定位和核心评测使用相同传感时标。

终端一，测绘辅助图和冻结 T10，在 329 帧困难诊断前缀上执行实时匹配：

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="$PWD/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && roslaunch "$PWD/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1/enwide.launch" method:=T10 runner:=/home/jian/p64_r3_q11_r5_t11_ws/run/build/causal map:="$PWD/run/enwide_survey_aided/target/map.pcd" tile:="$PWD/run/enwide_survey_aided/target/normals.pcd" cache:="$PWD/run/enwide_survey_aided/target/legacy_cache" anchor:="$PWD/run/enwide_full_input_v2/anchor.tsv" ouster_metadata:="$PWD/run/assets/os_enwide.json" normalized_input:=true lidar_topic:=/ouster/points_imu output:="$PWD/run/rviz_t10_$(date +%s)" finish_after_scans:=329 rviz:=true
```

终端二，原速播放标准化诊断包：

```bash
source /opt/ros/noetic/setup.bash && rosbag play --delay=1 --queue=100 --rate=1.0 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d_gyro_prefix33.bag
```

原速完整 A 回放处理 1,189/1,189 帧，与同地图、同传感输入的 C++ 直接回放逐帧状态矩阵完全一致。受并行实验和可视化发布影响，此次 ROS1 输出吞吐 2.16 Hz，最大积压 1,010 帧。桥记录的扫描到输出延迟中位数 224.61 s，最大 436.00 s。该结果属于真实积压的工程证据，10 Hz 实时部署未通过。 [完整传输回执](FULL_ROS_TRANSPORT.json)

T10 的独立无界面回放与 RViz 回放各输出 329/329 帧，均与直接 C++ 回放逐帧完全一致，实际发布四次探测。RViz 已订阅地图、扫描、Path、姿态候选、弱轴、风险与恢复事件。候选实际只有一个模式。RViz 路径的吞吐 2.55 Hz，最大积压 275 帧。两次运行的并行负载不同，吞吐差不用于比较 GUI 开销。原继承启动入口的显示节点名含非法句点，T12 修正为 `t12_rviz`，以修正后实测为准。 [RViz 实际订阅](RVIZ_ACTUAL_SUBSCRIPTIONS.txt) · [桥接实测](FULL_ROS_TRANSPORT.json)
