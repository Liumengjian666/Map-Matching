# ROS1 实际回放

使用本研究编译的 T10 因果 C++ 核心和真实 FusionPortable 的 window_1467/sensor_window.bag。RViz 发布先验地图、实时扫描、轨迹、候选、弱轴、风险状态和恢复事件。风险与事件消息来自实际状态机及末级验收。参考轨迹不进入在线估计。

## 构建

    cd /home/jian/p64_r3_q11_r5_t10_ws && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && "$D/build.sh" "$PWD/run/build_telemetry"

## 终端一

在本终端按下面四种方式之一设定算法，然后执行共用的 roslaunch 命令。默认配置为 T10。

    export T10_ARM=T5_A T10_VARIANT=D0 T10_SCREEN=B0 T10_RISK=C0
    export T10_ARM=T5_D T10_VARIANT=D0 T10_SCREEN=B0 T10_RISK=C0
    export T10_ARM=T5_D T10_VARIANT=E0 T10_SCREEN=B0 T10_RISK=C0
    export T10_ARM=T5_D T10_VARIANT=E0 T10_SCREEN=B2 T10_RISK=C2

以上依次为原生 NDT、D0、E0 和 T10。

    cd /home/jian/p64_r3_q11_r5_t10_ws && source /opt/ros/noetic/setup.bash && export T9_R5_WORKSPACE=/home/jian/p64_r3_q11_r5_ws && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && export ROS_PACKAGE_PATH="$D/ros1:${ROS_PACKAGE_PATH:-}" && mkdir -p "$PWD/run/ros_cache" && ln -sfn "$T9_R5_WORKSPACE/run/t3_strong_fine/tiles/tile1470.npz" "$PWD/run/ros_cache/tile1470_035.npz" && roslaunch "$D/ros1/t10.launch" runner:="$PWD/run/build_telemetry/causal" map:="$T9_R5_WORKSPACE/run/corridor_complete/ndt_map_v015.pcd" tile:="$T9_R5_WORKSPACE/run/t3_strong_fine/tiles/tile1470.pcd" cache:="$PWD/run/ros_cache" anchor:="$T9_R5_WORKSPACE/run/t3_strong_fine/window_1467/anchor.tsv" output:="$PWD/run/ros_session_$(date +%s)" arm:="${T10_ARM:-T5_D}" variant:="${T10_VARIANT:-E0}" screen:="${T10_SCREEN:-B2}" risk:="${T10_RISK:-C2}" rviz:=true

## 终端二

低速功能回放

    source /opt/ros/noetic/setup.bash && rosbag play --keep-alive --delay=1 --queue=180 -r 0.35 /home/jian/p64_r3_q11_r5_ws/run/t3_strong_fine/window_1467/sensor_window.bag

原始速率回放

    source /opt/ros/noetic/setup.bash && rosbag play --keep-alive --delay=1 --queue=180 -r 1.0 /home/jian/p64_r3_q11_r5_ws/run/t3_strong_fine/window_1467/sensor_window.bag

原始速率首轮 A 回放使用 rosbag 默认退出时只完成 22/24 帧。重试保留发布进程直到收到完整回放结果，原始录包和发送节奏不变。冒烟测试使用 headless ROS1，图形渲染未计时。

端到端延迟用本地单调时钟配对 LiDAR 输入和位姿输出。积压为桥已接收但尚未输出位姿的扫描数。时标滞后以最新接收扫描时标为基准。预测时间表分别记录相邻实际 UKF 预测调用的墙钟间隔与传感器时差。恢复之后的预测间隔通过下一扫描观察。算法全程同步。
