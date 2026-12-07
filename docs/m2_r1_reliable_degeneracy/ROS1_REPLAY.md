# M0+M2 真实 ROS1

终端一编译独立研究工作区。保持已归档的 M0/M1-R2 文件及原生地图路径。

```bash
cd /home/jian/m2_r1_ws && python3 docs/m2_r1_reliable_degeneracy/build.py /home/jian/m1_r2_ws/run/prototype run/build "$PWD/docs/m1_r1_information_preserving_ndt"
```

终端一启动 M0+M2。通过 `enable:=0` 可运行完全相同的原生 M0。青色双向箭头显示可信的平移子空间，橙色显示旋转轴向，文本区分状态、候选维数、可靠性与有效支撑。

```bash
cd /home/jian/m2_r1_ws && source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="$PWD/docs/m2_r1_reliable_degeneracy/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && t12=/home/jian/p64_r3_q11_r5_t12_ws/run && map="$t12/enwide_survey_aided/target" && roslaunch m2_r1_replay m2.launch enable:=1 runner:="$PWD/run/build/causal" map:="$map/map.pcd" tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$t12/enwide_full_input_v2/anchor.tsv" ouster_metadata:="$t12/assets/os_enwide.json" output:="$PWD/run/ros_m2_$(date +%s)"
```

终端二播放原速公开数据：

```bash
source /opt/ros/noetic/setup.bash && rosbag play --delay=1 --queue=100 --rate=1.0 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d_gyro_prefix33.bag
```

实测使用真实输入和原生定位，关／开都得到 329 帧且与离线 M0 逐帧相同。批量复测通过隔离 ROS master 完成：

```bash
cd /home/jian/m2_r1_ws && docs/m2_r1_reliable_degeneracy/run_ros.sh run/ros_reproduced
```

[实测回放](ROS1_RUNTIME_RESULTS.csv) · [实际 RViz 订阅](RVIZ_ENABLED_TOPICS.txt)
