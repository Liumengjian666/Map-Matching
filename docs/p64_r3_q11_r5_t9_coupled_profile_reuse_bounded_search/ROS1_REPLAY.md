# ROS1 真实传感器回放

C++ 进程消费当前录包的 LiDAR 和 IMU，发布 UKF 轨迹与 TF。RViz 显示先验地图、扫描、轨迹、弱轴、候选及恢复事件。跟踪目录保存触发、提交与回退。沿用历史时标及标定条件。

构建

    cd /home/jian/p64_r3_q11_r5_t9_ws && docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search/build.sh "$PWD/run/ros_build"

终端一

    cd /home/jian/p64_r3_q11_r5_t9_ws && source /opt/ros/noetic/setup.bash && export T9_R5_WORKSPACE=/home/jian/p64_r3_q11_r5_ws && T9_DOC="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && export ROS_PACKAGE_PATH="$T9_DOC/ros1:${ROS_PACKAGE_PATH:-}" && mkdir -p "$PWD/run/ros_cache" && ln -sfn "$T9_R5_WORKSPACE/run/t3_strong_fine/tiles/tile1470.npz" "$PWD/run/ros_cache/tile1470_035.npz" && roslaunch "$T9_DOC/ros1/t9.launch" runner:="$PWD/run/ros_build/causal" map:="$T9_R5_WORKSPACE/run/corridor_complete/ndt_map_v015.pcd" tile:="$T9_R5_WORKSPACE/run/t3_strong_fine/tiles/tile1470.pcd" cache:="$PWD/run/ros_cache" anchor:="$T9_R5_WORKSPACE/run/t3_strong_fine/window_1467/anchor.tsv" output:="$PWD/run/ros_session_$(date +%s)" variant:=D2 rviz:=true

终端二

    source /opt/ros/noetic/setup.bash && rosbag play -r 0.35 /home/jian/p64_r3_q11_r5_ws/run/t3_strong_fine/window_1467/sensor_window.bag

检查 track/trajectory.csv 的时标和每帧更新数，以及 track/t5_events.csv。当前速率用于功能验收。吞吐率、队列积压及扫描端到端延迟需要另测。

T9 无 RViz 渲染冒烟测试实际处理 24 条雷达扫描。现场核对了 IMU 与雷达订阅、地图、扫描、轨迹、候选、弱轴、恢复事件及 TF 话题。CSV 和话题清单随报告提交。结构候选与弱轴仅在实际触发后发布。RViz 配置随交付，图形渲染与 10 Hz 吞吐率没有作为本次冒烟测试的验收项。
