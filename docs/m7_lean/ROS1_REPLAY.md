# Shield1 ROS1 回放

定位入口使用冻结先验地图和已验证状态交接。安装与运行依赖沿用冻结公共数据实验。

```bash
cd /home/jian/m7_lean_ws && mkdir -p run && ln -s /home/jian/m6_recovery_ws/run/{tracker,BIEVR,fast_gicp,vgicp_build} run/ && bash docs/m7_lean/build.sh
```

终端 1 启动定位和 RViz。

```bash
source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH=/home/jian/m7_lean_ws/docs/m7_lean/ros:${ROS_PACKAGE_PATH:-} && roslaunch m7_shield1_lean shield1.launch variant:=J threads:=8 rviz:=true
```

终端 2 原速播放真实录包。默认两端使用同一 ROS master；独立脚本使用专用 master。

```bash
source /opt/ros/noetic/setup.bash && rosbag play --clock --start 251 --duration 295 --rate 1.0 /home/jian/shield1_mechanism_ws/run/shield1_cached.bag --topics /livox/lidar /livox/imu
```

实际验收脚本与证据生成。

```bash
cd /home/jian/m7_lean_ws && bash docs/m7_lean/run.sh J full 0 && bash docs/m7_lean/replay_ros.sh J
cd /home/jian/m7_lean_ws && python3 docs/m7_lean/evaluate.py "$PWD" && python3 docs/m7_lean/analyze_ros.py "$PWD"
```

显示冻结地图、当前扫描、实际粗细匹配输入、因果 IMU 预测、匹配与后验轨迹、M2 弱轴及分支/地图观测状态。NDT 或 F 由显示文本的首项标识，无可靠图观测显示 NO_RELIABLE_MAP。该状态只表示本次未提交地图位姿。


## 实测记录

本机 Ryzen 7 5800H、8 线程，完整原速播放，RViz 同时实际订阅并渲染。观测到 2,917 个输入消息（含起点前预滚动），处理 2,874 个输出。交接后 2,875 个输入中，包尾一个扫描缺合格尾部 IMU，留在同步队列。实测输入 10.000 Hz、输出 10.003 Hz、末 60 秒输出 10.000 Hz。内部同步队列瞬时峰值 2，输出时剩余最多 1。首/末 60 秒输出时标滞后中位 10.29/10.64 ms，未见持续增长。

输出时标滞后中位/P95/最大 10.53/17.35/87.09 ms。完整回调中位/P95/最大 14.16/18.32/89.05 ms，定位核心 P95/最大 16.21/86.73 ms；ROS 发布调用 P95 0.44 ms。峰值定位进程 RSS 298,676 KiB，累计 CPU 约一个逻辑核的 70.5%，不含 rosbag、RViz。全部 2,874 条输出按时间戳与离线位姿、分支、点数和观测决定精确一致。该数据链在本机和这条录包通过 10 Hz，Shield1 完整定位精度单独为 FAIL。 [ROS1 数值](ROS1_RUNTIME_RESULTS.csv) · [消息记录](ROS1_OBSERVER.csv.gz) · [RViz 订阅](ROS1_VISUAL_TOPICS.txt) · [RViz 实际画面](RVIZ_RUN.png)
