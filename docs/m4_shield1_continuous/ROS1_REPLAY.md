# ROS1 原速实测

先生成质心和去程锚点。程序直接订阅原始 Livox 和 IMU，运行实际配准及原生 UKF。RViz 配置为 map 固定坐标，显示冻结地图、当前扫描、粗采样、细采样、匹配位姿、后验轨迹和只读 M2 方向标记。无可信平移弱轴时删除方向箭头。状态话题 /m4/io 提供可观测输出序号和同步队列。

终端 1 单行。

```bash
source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH=/home/jian/m4_shield1_ws/docs/m4_shield1_continuous/ros:${ROS_PACKAGE_PATH:-} && roslaunch m4_shield1 shield1.launch arm:=F rviz:=true
```

终端 2 单行。提前约 15 秒留出共同初始化和 IMU 传播。

```bash
source /opt/ros/noetic/setup.bash && rosbag play --clock --start 239.5 --rate 1.0 /home/jian/shield1_mechanism_ws/run/shield1_cached.bag --topics /livox/lidar /livox/imu
```

正式测速对 F 使用无界面 ROS1 整段原速回放。观测端收 3,032 条 LiDAR（含暖启动），约 10.000 Hz。返程输出 2,874 条约 10.003 Hz，模拟时钟滞后中位 3.71 ms、P95 12.03 ms、最大 83.01 ms，当期待同步队列深度峰值 2，没有持续增长。录包尾留 1 条末端 IMU 覆盖不足的扫描。该测试为本机 F 单臂，未认证 Jetson 部署或带 RViz 全程渲染开销。

另在原速短窗启动 RViz 并核验图层话题。已实际收到 map 坐标系的细采样点云和匹配/后验话题。独立保存 ROS1 指标及状态机时间序列。原速回放 F 的分叉状态与离线完整对照逐字节一致。
