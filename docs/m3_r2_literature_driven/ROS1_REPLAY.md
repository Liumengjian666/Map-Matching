# 真实 ROS1 回放

以下入口要求已完成作者编译、固定图资产构建、适配编译。使用独立工作区。

终端一启动原生 NDT、只读 M2/MID 和 RViz。输出目录首次运行由节点创建。

```bash
source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH="/home/jian/m3_r2_ws/docs/m3_r2_literature_driven/ros1:/home/jian/m3_r2_ws/docs/m3_r1_stable_micro_geometry/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:/home/jian/p64_r3_q11_r5_t12_ws/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}" && roslaunch m3_r2_replay m3r2.launch runner:=/home/jian/m3_r2_ws/docs/m3_r2_literature_driven/runner.sh patches:=/home/jian/m3_r2_ws/run/fixed_assets/ENWIDE.bin map:=/home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/target/map.pcd tile:=/home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/target/normals.pcd cache:=/home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/target/legacy_cache anchor:=/home/jian/p64_r3_q11_r5_t12_ws/run/enwide_full_input_v2/anchor.tsv ouster_metadata:=/home/jian/p64_r3_q11_r5_t12_ws/run/assets/os_enwide.json output:=/home/jian/m3_r2_ws/run/user_ros_m3r2 m3_enable:=1
```

终端二播放真实传感器录包。两终端 ROS_MASTER_URI 保持一致。

```bash
source /opt/ros/noetic/setup.bash && rosbag play --delay=1 --queue=100 --rate=1.0 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d_gyro_prefix33.bag
```

用 m3_enable:=0 可以独立关闭 MID。运行实测对应 run_ros.sh。Ceres 的独立安装路径由 runner.sh 加入旧桥接子进程的运行环境。RViz 的绿色为 MID 密集采样区域，蓝色为普通有效点，紫色为未知。 [订阅回读](RVIZ_TOPICS.txt) · [实时轨迹](ROS1_ENWIDE_TRAJECTORY.csv)
