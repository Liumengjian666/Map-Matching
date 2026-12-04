# FusionPortable ROS1 回放

使用短窗冻结目标、对应的 3.5 cm 几何缓存和统一初值。在科研机已用从原始归档抽取的真实 Ouster 与 STIM300 消息完成 30 帧实际计算。GUI、弱方向和候选相关图层依赖 RViz 以外的实际事件触发。短窗 ROS1 回放中候选机制未触发。

终端一启动定位节点和 RViz，用一个新输出目录启动。

```bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="$PWD/docs/p64_r3_q11_r4_map_guided_fine_geometry/ros1:$ROS_PACKAGE_PATH" PYTHONPATH="/home/jian/p64_r3_q11_r4_ws/docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination:$PYTHONPATH" && roslaunch "$PWD/docs/p64_r3_q11_r4_map_guided_fine_geometry/ros1/fusionportable_corridor.launch" runner:=/home/jian/p64_r3_q11_r4_ws/run/r4/build/causal map:="$PWD/run/corridor_complete/ndt_map_v015.pcd" cache:="$PWD/run/corridor_complete/tiles" anchor:="$PWD/run/corridor_complete/anchor.tsv" reference:="$PWD/run/assets/official_corridor_day.txt" output:="$PWD/run/corridor_complete/ros_rviz_new" finish_after_scans:=30
```

终端二以 0.5 倍速度回放原归档抽取的真实 ROS 录包消息。

```bash
source /opt/ros/noetic/setup.bash && rosbag play --rate 0.5 /dev/shm/fp_r5/ros_input40/sensors.bag
```

内存盘重启后清空。可用以下命令恢复 40 帧实际录包，输出路径提前确保为空。

```bash
cd /home/jian/p64_r3_q11_r5_ws && mkdir -p /dev/shm/fp_r5 && source /opt/ros/noetic/setup.bash && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/prepare_prefix_replay.py /home/jian/下载/20220216_corridor_day.bag.7z run/assets/bag.metadata.sparse.7z run/assets/official_corridor_day.txt /dev/shm/fp_r5/ros_input40 --frames 30
```

RViz 的 Published reference coordinates 图层默认关闭。开启后以作者发布坐标显示轨迹，并保留参考坐标物理原点待核实的限制。参考路径通过独立 ROS 话题可视化，定位器输入为初值文件、当前传感器消息和先验地图。
