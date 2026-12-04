# 实际 ROS1 启动和回放

无头自检实际处理传感器并保留首帧前 IMU。RViz 配置显示地图、实时扫描、轨迹、候选位姿、弱向。用于人工回放时先启用订阅。已见 1467 短窗的公开传感器回放未合成轨迹，也不注入干预。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && bash docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery/ros_smoke.sh
~~~

终端一运行真实节点和 RViz。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && export ROS_PACKAGE_PATH="$PWD/$T5/ros1:${ROS_PACKAGE_PATH:-}" && mkdir -p "$OUT/ros_cache" && ln -sfn "$PWD/run/t3_strong_fine/tiles/tile1470.npz" "$OUT/ros_cache/tile1470_035.npz" && roslaunch "$T5/ros1/t5.launch" runner:="$PWD/$OUT/bin_full/causal" map:="$PWD/$R5/ndt_map_v015.pcd" tile:="$PWD/run/t3_strong_fine/tiles/tile1470.pcd" cache:="$PWD/$OUT/ros_cache" anchor:="$PWD/run/t3_strong_fine/window_1467/anchor.tsv" output:="$PWD/$OUT/ros_interactive_$(date +%s)" rviz:=true
~~~

终端二播放真实窗口。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && rosbag play -r 0.35 run/t3_strong_fine/window_1467/sensor_window.bag
~~~
