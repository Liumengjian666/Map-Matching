# ROS1 与 RViz

先按复现命令生成 1467–1490 的真实传感器短窗及 tile1470。终端一启动真实算法及 RViz，终端二播放录包。输出路径必须是新目录。界面采用已验证的 ROS 桥接节点，轨迹计算在独立 T3 C++ 可执行程序内完成。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t3_strong_fine/env.sh && export ROS_PACKAGE_PATH="$PWD/$T3/ros1:$ROS_PACKAGE_PATH" && mkdir -p "$OUT/ros_cache" && ln -sfn "$PWD/$OUT/tiles/tile1470.npz" "$OUT/ros_cache/tile1470_035.npz" && roslaunch "$T3/ros1/t3.launch" runner:="$PWD/$OUT/bin/causal" map:="$PWD/$R5/ndt_map_v015.pcd" tile:="$PWD/$OUT/tiles/tile1470.pcd" cache:="$PWD/$OUT/ros_cache" anchor:="$PWD/$OUT/window_1467/anchor.tsv" output:="$PWD/$OUT/ros_rviz_review" rviz:=true
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && rosbag play -r 0.8 run/t3_strong_fine/window_1467/sensor_window.bag
~~~

自动验收使用独立 ROS master 和无 GUI 模式。已复核真实 LiDAR 与 IMU 订阅、地图、扫描、候选、弱轴、轨迹与 TF 主题。RViz 配置已交付，GUI 没有在无头回放中截图验收。 [ROS1 结果](ROS1_REPLAY_RECEIPT.json)

第一次回放把共同起点设在首帧 LiDAR 头，桥接节点据此丢弃了首帧前的 20 条 IMU。修正后从同一短窗的第一条 IMU 开始读入，保留首帧前的运动传播。24 帧的时标、每帧 IMU 数量及最终位姿矩阵与文件式 D 臂逐项一致，每帧最多一次地图观测。
