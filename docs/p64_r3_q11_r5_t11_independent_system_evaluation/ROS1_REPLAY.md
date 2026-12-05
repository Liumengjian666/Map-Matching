# ROS1 一键回放

支持原生 A、E0、T10 磁盘桥及 T10 等价内存桥。390 行 CSV 中含 389 条真实 IILABS west 传感器扫描。使用官方数据范围和已有独立地图，参考不进入在线处理。RViz 可显示地图、扫描、轨迹、弱轴、风险状态、候选及恢复事件。弱轴、候选和恢复事件只在实际出现时发布。

构建

    cd /home/jian/p64_r3_q11_r5_t11_ws && source /opt/ros/noetic/setup.bash && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && "$D/build.sh" "$PWD/run/reproduce_build" && /usr/bin/python3 "$D/public_inputs.py" west "$PWD/run/reproduce_assets" && /usr/bin/python3 "$D/public_inputs.py" fine "$PWD/run/reproduce_assets"

终端一先选一项环境配置，依次为 A、E0、原 T10、内存 T10

    export T11_ARM=T5_A T11_VARIANT=D0 T11_SCREEN=B0 T11_RISK=C0 T11_TRANSPORT=memory
    export T11_ARM=T5_D T11_VARIANT=E0 T11_SCREEN=B0 T11_RISK=C0 T11_TRANSPORT=memory
    export T11_ARM=T5_D T11_VARIANT=E0 T11_SCREEN=B2 T11_RISK=C2 T11_TRANSPORT=disk
    export T11_ARM=T5_D T11_VARIANT=E0 T11_SCREEN=B2 T11_RISK=C2 T11_TRANSPORT=memory

终端一使用同一 roslaunch 命令

    cd /home/jian/p64_r3_q11_r5_t11_ws && source /opt/ros/noetic/setup.bash && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && OLD=/home/jian/p64_r3_q11_r5_ws && ASSETS="$PWD/run/reproduce_assets" && MAP=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/nav_a_diff_prior_voxel0p15.pcd && export ROS_PACKAGE_PATH="$D/ros1:${ROS_PACKAGE_PATH:-}" && mkdir -p "$PWD/run/replay_cache" && ln -sfn "$OLD/run/t3_strong_fine/tiles/tile1470.npz" "$PWD/run/replay_cache/tile1470_035.npz" && roslaunch "$D/ros1/t11.launch" runner:="$PWD/run/reproduce_build/causal" map:="$MAP" tile:="$ASSETS/iilabs_normals.pcd" cache:="$PWD/run/replay_cache" anchor:="$ASSETS/west/full/anchor.tsv" output:="$PWD/run/interactive_$(date +%s)" sensor:=livox lidar_topic:=/eve/lidar3d imu_topic:=/eve/livox/imu imu_scale:=9.80665 imu_quat:='[0.,0.,0.,1.]' start_ns:="$(awk 'NR==1{print $1}' "$ASSETS/west/full/scans.tsv")" imu_start_ns:="$(awk 'NR==1{print $1}' "$ASSETS/west/full/imu.tsv")" finish_after_scans:="$(wc -l < "$ASSETS/west/full/scans.tsv")" arm:="${T11_ARM:-T5_D}" variant:="${T11_VARIANT:-E0}" screen:="${T11_SCREEN:-B2}" risk:="${T11_RISK:-C2}" transport:="${T11_TRANSPORT:-memory}" rviz:=true

终端二按原速播放

    source /opt/ros/noetic/setup.bash && rosbag play --keep-alive --delay=1 --queue=250 -r 1.0 /home/jian/p64_r3_q11_r5_t11_ws/run/reproduce_assets/west/natural_qualification.bag

无 GUI 的 E4 正式复测

    cd /home/jian/p64_r3_q11_r5_t11_ws && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && T11_VISUAL_SINK=1 "$D/ros_run.sh" "$PWD/run/reproduce_build/causal" "$PWD/run/reproduce_assets" "$PWD/run/reproduce_ros_mem" 11922 T10 memory true west

正式 E4 订阅可视化消息以驱动序列化和 TCPROS。RViz 图形帧率未作为测试。长窗结束后检查轨迹行数、时标连续性、每帧更新不超过一次和最大积压。
