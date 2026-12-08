# Shield1 原速 ROS1 与 RViz

需先按 [复现命令](REPRODUCE.md) 生成合法 `run/short/handoff.txt` 和同目录的 `author_motion.csv`。可切换 A、B 或 F；本轮实际原速验收 F，启动 RViz，不把旧失败轨迹作为此次验收。

终端 1

```bash
source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH=/home/jian/m4_handoff_ws/docs/m4_state_handoff/ros:${ROS_PACKAGE_PATH:-} && roslaunch m4_shield1_handoff shield1.launch arm:=F threads:=8 rviz:=true
```

终端 2

```bash
source /opt/ros/noetic/setup.bash && rosbag play --clock --start 251 --rate 1.0 /home/jian/shield1_mechanism_ws/run/shield1_cached.bag --topics /livox/lidar /livox/imu
```

可独立复跑带观察器的完整原速录像。这个脚本启动专用 ROS master。

```bash
cd /home/jian/m4_handoff_ws && M4_DURATION=295 M4_RVIZ=true bash docs/m4_state_handoff/replay_ros.sh
cd /home/jian/m4_handoff_ws && python3 docs/m4_state_handoff/analyze_ros.py run/ros_test run/full docs/m4_state_handoff
```

图层包括冻结地图、实时扫描、粗细采样、交接初始位姿、IMU 预测、匹配位姿、滤波后验轨迹、地图观测提交标志及只读 M2 弱轴。提交标志表示调用链实际使用了一次地图观测，几何有效性仍须以支撑和参考核验。RViz 和定位均用原图坐标 `map`，UKF 的内部重力对齐对其它 ROS 客户端透明。

本机带 RViz 全返程实测收到 2,917 条输入（含启动前缓冲区），输出 2,874 条。实际输入、输出频率约 10.000、10.003 Hz，输出传感器时标约 10.000 Hz。时标滞后中位 8.35 ms、P95 16.63 ms、最大 80.46 ms。回调端到端 P95 17.81 ms。同步队列进事件时瞬时峰值 2，输出时最大剩余 1，没有持续积压。包尾 1 帧因 IMU 覆盖不足未出队。定位进程平均累计约 60% 单逻辑 CPU，采样峰值 RSS 274,296 KiB，不含 RViz 和 rosbag 的内存。全部 2,874 条 ROS 位置与离线 F 逐帧一致，故共享同样的条件性定位误差和尾部失锁。 [ROS1 测速](ROS1_RUNTIME_RESULTS.csv) · [RViz 订阅证据](ROS1_VISUAL_TOPICS.txt)
