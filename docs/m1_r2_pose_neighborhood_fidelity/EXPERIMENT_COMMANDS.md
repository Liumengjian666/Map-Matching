# 实际复现命令

以独立工作区 `/home/jian/m1_r2_ws` 和冻结 R1 编译目录为基准。双图共框和传感器合同沿用 R1。原始地图、IMU、质心锚和参考文件没有更换。

共状态分叉：

```bash
cd /home/jian/m1_r2_ws && t=/home/jian/p64_r3_q11_r5_t12_ws/run && taskset -c 2 env R2_AUDIT=1 M0_RUNNER="$PWD/run/prototype/causal" docs/m1_r1_information_preserving_ndt/m0.sh "$t/enwide_full_input_v2" "$t/enwide_survey_aided/target" run/common_state
```

冻结帧和等预算机制：

```bash
cd /home/jian/m1_r2_ws && d=docs/m1_r2_pose_neighborhood_fidelity && python3 "$d/prepare_frames.py" /home/jian/m1_r1_ws/run /home/jian/p64_r3_q11_r5_t12_ws/run run/fixed_frames.tsv && taskset -c 6 env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 run/prototype/causal r2-fixed run/fixed_frames.tsv run/fixed && python3 "$d/fixed_gate.py" run/fixed/fixed.csv >run/fixed_gate.json
```

连续回放及报表：

```bash
cd /home/jian/m1_r2_ws && d=docs/m1_r2_pose_neighborhood_fidelity && "$d/run_public.sh" run/replay && "$d/run_ros.sh" run/ros && OPENBLAS_NUM_THREADS=1 python3 "$d/analyze.py" run "$d"
```

同核转向窗时间复核：

```bash
cd /home/jian/m1_r2_ws && t=/home/jian/p64_r3_q11_r5_t11_ws/run/assets/turn/full && m=/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map && export M1_RUNNER="$PWD/run/prototype/causal" && mkdir -p run/paired && for arm in OFF M1 R2_FIXED R2_ADAPT; do taskset -c 8 env M1_METHOD="$arm" docs/m1_r1_information_preserving_ndt/m1.sh "$t" "$m" "run/paired/$arm" || exit; done
```
