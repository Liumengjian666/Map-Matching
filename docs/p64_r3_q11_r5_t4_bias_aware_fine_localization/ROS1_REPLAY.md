# 实际 ROS1 启动和传感器回放

快速无头自检使用本仓库的真实定位 C++ 进程。验收包从公开原始点云和 IMU 消息中按指定窗口重封装，保留消息头和实测值。扫描逐点时标未进入这一冻结在线对照。使用者可用同一 launch 播放原始 Ouster ROS bag。输出目录使用独立新路径。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && bash "$T4/build_causal.sh" run/t4_bias_aware/bin_display && bash "$T4/ros_smoke.sh"
~~~

终端一启动实际定位及 RViz。地图、扫描、实时轨迹、强向观测、候选、弱轴箭头、细匹配和保留删除点由真实运行节点输出。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && export ROS_PACKAGE_PATH="$PWD/$T4/ros1:${ROS_PACKAGE_PATH:-}" && mkdir -p "$OUT/ros_cache" && ln -sfn "$PWD/run/t3_strong_fine/tiles/tile1470.npz" "$OUT/ros_cache/tile1470_035.npz" && roslaunch "$T4/ros1/t4.launch" runner:="$PWD/$OUT/bin_display/causal" map:="$PWD/$R5/ndt_map_v015.pcd" tile:="$PWD/run/t3_strong_fine/tiles/tile1470.pcd" cache:="$PWD/$OUT/ros_cache" anchor:="$PWD/run/t3_strong_fine/window_1467/anchor.tsv" output:="$PWD/$OUT/ros_interactive_$(date +%s)" arm:=T4_F rviz:=true
~~~

终端二开始播放。等待订阅节点建好再运行。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && rosbag play -r 0.8 run/t3_strong_fine/window_1467/sensor_window.bag
~~~
