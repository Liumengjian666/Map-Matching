# 实际复现命令

前缀是由独立两条官方录包的已传输字节重封，原文件的现有字节保持不变。以下目录在本次主机保留。

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/enwide_reference.py run/assets/gt-tunnel_s.csv run/assets/gt-tunnel_d.csv
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && rosbag info --yaml run/assets/s_head.bag && rosbag info --yaml run/assets/d_head.bag
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws/run/coin_ws && source /opt/ros/noetic/setup.bash && catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 '-DCMAKE_EXE_LINKER_FLAGS=-Wl,--no-as-needed /usr/lib/x86_64-linux-gnu/libusb-1.0.so.0'
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && source run/coin_ws/devel/setup.bash && export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 && roslaunch docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/enwide_mapping.launch
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && rosbag play --clock --delay=2 --rate=0.5 run/assets/s_head.bag
```

建图时记录 `/Odometry`，本轮输出在 `run/map_smoke_ros/odom.bag`，作者 PCD 存在 `run/COIN-LIO/PCD/scans.pcd`。

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/prepare_enwide_smoke.py run/COIN-LIO/PCD/scans.pcd run/map_smoke_ros/odom.bag run/assets/d_head.bag run/assets/os_enwide.json "run/enwide_smoke_repro_$(date +%s)"
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && t11=/home/jian/p64_r3_q11_r5_t11_ws && for arm in A ICP GICP MRNDT; do "$t11/docs/p64_r3_q11_r5_t11_independent_system_evaluation/run_case.sh" "$t11/run/build/causal" run/enwide_smoke_v2 "run/enwide_tech_v2/$arm" run/enwide_smoke_v2/map.pcd run/enwide_smoke_v2/normals.pcd "$arm" X 0; done
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/run_ros1_smoke.sh /home/jian/p64_r3_q11_r5_t11_ws/run/build/causal run/enwide_smoke_v2 run/assets/d_head.bag run/assets/os_enwide.json "run/ros_a_repro_$(date +%s)" A 12416 .5
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/run_ros1_smoke.sh /home/jian/p64_r3_q11_r5_t11_ws/run/build/causal run/enwide_smoke_v2 run/assets/d_head.bag run/assets/os_enwide.json "run/ros_gicp_repro_$(date +%s)" GICP 12417 1
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/summarize_smoke.py run docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation
```

官方长连接曾中途关闭。恢复脚本按确实落盘的偏移续传，两条文件均核对官方长度、ROS bag 标识，输出 SHA-256。历史数据获取运行于用户态 `p64-t12-enwide-s.service` 与 `p64-t12-enwide-d.service`，当前已完成。

```bash
systemctl --user status p64-t12-enwide-s.service p64-t12-enwide-d.service
```

完整录包与原始全图无注入基线：

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && rosbag info --yaml run/assets/tunnel_s.bag && rosbag info --yaml run/assets/tunnel_d.bag
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/prepare_enwide_full.py query run/assets/tunnel_d.bag run/enwide_full_input_v2 --odom run/map_full/odom.bag --metadata run/assets/os_enwide.json
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/prepare_enwide_full.py map run/map_full/pcd run/enwide_full_target
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/run_enwide_full_baselines.sh run/enwide_full_target run/enwide_full_input_v2 run/enwide_continuous
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/evaluate_enwide.py run/map_full/odom.bag run/assets run/enwide_continuous --output run/enwide_contract
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/survey_georeference.py run/assets/tunnel_s.bag run/map_full/odom.bag run/assets/gt-tunnel_s.csv run/enwide_contract/survey_fit.json run/enwide_survey_aided
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && T12_CORES='8 10 12 14' docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/run_enwide_full_baselines.sh run/enwide_survey_aided/target run/enwide_full_input_v2 run/enwide_survey_continuous
```

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/evaluate_enwide.py run/map_full/odom.bag run/assets run/enwide_survey_continuous --output run/enwide_survey_contract
```

完整传感器预处理包只含实时配准输入，不包含参考或估计轨迹：

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/make_sensor_bag.py run/enwide_full_input_v2 run/assets/tunnel_d_gyro_normalized.bag
```

条件性自然困难采用从首帧连续回放到 33 s 的统一因果前缀：

```bash
cd /home/jian/p64_r3_q11_r5_t12_ws && t11=/home/jian/p64_r3_q11_r5_t11_ws && for arm in D0 E0 T10; do "$t11/docs/p64_r3_q11_r5_t11_independent_system_evaluation/run_case.sh" "$t11/run/build/causal" run/enwide_difficulty_prefix "run/enwide_recovery_diag/$arm" run/enwide_survey_aided/target/map.pcd run/enwide_survey_aided/target/normals.pcd "$arm" X 0; done
```
