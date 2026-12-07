# 实验复现命令

构建冻结源码的独立插桩版本并准备 351 帧因果诊断前缀：

```bash
cd /home/jian/p64_r3_q11_r5_t13_ws && d="$PWD/docs/p64_r3_q11_r5_t13_tunnel_failure_prevention" && "$d/build.sh" run/prototype && python3 "$d/prepare.py" /home/jian/p64_r3_q11_r5_t12_ws/run run
```

实际增益记录与惯性／影子分叉：

```bash
cd /home/jian/p64_r3_q11_r5_t13_ws && T13_RUNNER="$PWD/run/prototype/causal" docs/p64_r3_q11_r5_t13_tunnel_failure_prevention/run_diagnostics.sh
```

双图物理轴审计与目标剖面：

```bash
cd /home/jian/p64_r3_q11_r5_t13_ws && t12=/home/jian/p64_r3_q11_r5_t12_ws/run && export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 T9_VARIANT=E0 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 && run/prototype/profiles "$t12/enwide_full_target/map.pcd" "$t12/enwide_full_target/normals.pcd" run/profiles_raw.tsv run/profiles_raw.csv && run/prototype/profiles "$t12/enwide_survey_aided/target/map.pcd" "$t12/enwide_survey_aided/target/normals.pcd" run/profiles_aux.tsv run/profiles_aux.csv
```

全段原型和冻结 T10：

```bash
cd /home/jian/p64_r3_q11_r5_t13_ws && t12=/home/jian/p64_r3_q11_r5_t12_ws/run && d="$PWD/docs/p64_r3_q11_r5_t13_tunnel_failure_prevention" && export T13_RUNNER="$PWD/run/prototype/causal" && "$d/run_case.sh" "$t12/enwide_full_input_v2" "$t12/enwide_survey_aided/target" run/runs/P_ENWIDE P && "$d/run_case.sh" "$t12/enwide_full_input_v2" "$t12/enwide_survey_aided/target" run/runs/T10_ENWIDE T10
```

官方 COIN-LIO 使用 T12 隔离构建，记录原始运行输出的 /Odometry。另一个终端播放 TunnelD 原始包：

```bash
source /opt/ros/noetic/setup.bash && source /home/jian/p64_r3_q11_r5_t12_ws/run/coin_ws/devel/setup.bash && export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 && roslaunch coin_lio mapping_enwide.launch rviz:=false
```

```bash
source /opt/ros/noetic/setup.bash && rosbag play --clock --queue=300 --rate=1.0 /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d.bag
```

离线汇总：

```bash
cd /home/jian/p64_r3_q11_r5_t13_ws && d="$PWD/docs/p64_r3_q11_r5_t13_tunnel_failure_prevention" && OPENBLAS_NUM_THREADS=1 python3 "$d/analyze.py" run /home/jian/p64_r3_q11_r5_t12_ws/run "$d" && OPENBLAS_NUM_THREADS=1 python3 "$d/regression.py" run /home/jian/p64_r3_q11_r5_t11_ws/run "$d"
```

平移去畸变敏感性试验，使用先前后验速度及当前 IMU 预测姿态：

```bash
cd /home/jian/p64_r3_q11_r5_t13_ws && source /opt/ros/noetic/setup.bash && d="$PWD/docs/p64_r3_q11_r5_t13_tunnel_failure_prevention" && t12=/home/jian/p64_r3_q11_r5_t12_ws && /usr/bin/python3 "$d/deskew_control.py" "$t12/run" "$t12/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation" run/prefix run/diagnostics/A/states.csv run/deskew_prefix && T13_RUNNER="$PWD/run/prototype/causal" "$d/run_case.sh" run/deskew_prefix "$t12/run/enwide_survey_aided/target" run/runs/A_DESKEW A
```

ROS1 实际原速回放及参考可视化见 [ROS1_REPLAY.md](ROS1_REPLAY.md)。
