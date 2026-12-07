# 复现实验命令与固定资产

独立目录为 `/home/jian/m1_r1_ws`。实际固定列表为 TunnelD 199、221、223、244，IILABS west 30、130，east 30，turn 30，FusionPortable 历史窗口 1347 起的局部索引 3、12。同一个因果预测及原始预处理云用于每一组。硬件计时使用工作站固定线程；固定帧采用单线程，连续各实验臂通过 CPU 亲和性保持原生 NDT 单线程。固定曲线的所有方法查询相同的 23 个槽，位置范围 ±2.2 m，步长 0.2 m。

| 地图 | SHA256 |
|---|---|
| IILABS | `c72c5d6f19b622759f421f05c01c3ee09433ed9967a4b2df0f313129c744f158` |
| ENWIDE | `fd5ab373d19da0f8275317e49c99ab5356933f2ebfa2e6ea73b33ceb05e9530f` |
| FusionPortable | `11bf09c94d71c10f123f7229c0291229da958ef72718464e981591b3df6ebdbb` |

准备基线和构建：

```bash
cd /home/jian/m1_r1_ws && d="$PWD/docs/m1_r1_information_preserving_ndt" && t="$PWD/docs/p64_r3_q11_r5_t13_tunnel_failure_prevention" && "$t/build.sh" run/m0-build && M1_FROZEN_BUILD="$PWD/run/m0-build" "$d/build_m1.sh" run/m1-build
```

先完成共同基线，再生成固定帧及回放脚本所需源资产：

```bash
cd /home/jian/m1_r1_ws && d="$PWD/docs/m1_r1_information_preserving_ndt" && a=/home/jian/p64_r3_q11_r5_t11_ws/run && b=/home/jian/p64_r3_q11_r5_t12_ws/run && c=/home/jian/p64_r3_q11_r5_t13_ws/run && mkdir -p run/runs && "$d/m0.sh" "$b/enwide_full_input_v2" "$b/enwide_survey_aided/target" run/runs/M0_ENWIDE && for region in west east turn; do "$d/m0.sh" "$a/assets/$region/full" "$c/iilabs_map" "run/runs/M0_$region" || exit; done && "$d/m0.sh" /home/jian/p64_r3_q11_r5_ws/run/t3_strong_fine/window_1347 "$c/fusion_map" run/runs/M0_FUSION && python3 "$d/prepare_fixed.py" /home/jian run >run/fixed_frames.tsv
```

运行固定帧机制验收，确认输出的 pass_gate 后进行连续定位：

```bash
cd /home/jian/m1_r1_ws && d="$PWD/docs/m1_r1_information_preserving_ndt" && env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 run/m1-build/causal m1-fixed run/fixed_frames.tsv run/fixed && OPENBLAS_NUM_THREADS=1 python3 "$d/evaluate.py" run "$d" --fixed-only
```

共同连续输入及等预算西区对照：

```bash
cd /home/jian/m1_r1_ws && d="$PWD/docs/m1_r1_information_preserving_ndt" && mkdir -p run/reproduced && ln -s "$PWD/run/fixed" run/reproduced/fixed && "$d/run_public.sh" run/reproduced/runs && OPENBLAS_NUM_THREADS=1 python3 "$d/evaluate.py" run/reproduced "$d"
```

串行计时，同一个 CPU 核与转向窗：

```bash
cd /home/jian/m1_r1_ws && d="$PWD/docs/m1_r1_information_preserving_ndt" && t11=/home/jian/p64_r3_q11_r5_t11_ws/run && map=/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map && mkdir -p run/paired_timing && taskset -c 2 env M0_RUNNER="$PWD/run/m1-build/causal" "$d/m0.sh" "$t11/assets/turn/full" "$map" run/paired_timing/M0 && taskset -c 2 "$d/m1.sh" "$t11/assets/turn/full" "$map" run/paired_timing/M1
```

实际 ROS1 启动和原速回放在 [ROS1_REPLAY.md](ROS1_REPLAY.md)。单位、地图来源及时间限制在 [BASELINE_CONTRACT.md](BASELINE_CONTRACT.md)。
