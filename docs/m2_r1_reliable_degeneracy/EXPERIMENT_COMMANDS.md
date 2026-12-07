# 训练划分及公开数据复现

预先固定的门槛和开发帧见 [协议](PROTOCOL.md)。先 [编译](ROS1_REPLAY.md)，然后在独立工作区运行：

```bash
cd /home/jian/m2_r1_ws && d=docs/m2_r1_reliable_degeneracy && python3 "$d/prepare.py" /home/jian run/fixed.tsv && taskset -c 8 env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 run/build/causal m2-fixed run/fixed.tsv run/fixed
```

```bash
cd /home/jian/m2_r1_ws && docs/m2_r1_reliable_degeneracy/run_public.sh run/replay
```

```bash
cd /home/jian/m2_r1_ws && t=/home/jian/p64_r3_q11_r5_t12_ws/run && taskset -c 8 env M2_ENABLE=1 M2_FINE_TILE="$t/enwide_survey_aided/target/normals.pcd" M0_RUNNER="$PWD/run/build/causal" docs/m1_r1_information_preserving_ndt/m0.sh "$t/enwide_full_input_v2" "$t/enwide_survey_aided/target" run/fine_enwide
```

同核短窗单独比较，关闭额外 POST 对照：

```bash
cd /home/jian/m2_r1_ws && t=/home/jian/p64_r3_q11_r5_t11_ws/run/assets/turn/full && map=/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map && export M0_RUNNER="$PWD/run/build/causal" && mkdir -p run/paired && for mode in 0 1; do taskset -c 14 env M2_ENABLE="$mode" docs/m1_r1_information_preserving_ndt/m0.sh "$t" "$map" "run/paired/$mode" || exit; done
```

```bash
cd /home/jian/m2_r1_ws && d=docs/m2_r1_reliable_degeneracy && "$d/run_ros.sh" run/ros && OPENBLAS_NUM_THREADS=1 python3 "$d/analyze.py" run "$d"
```
