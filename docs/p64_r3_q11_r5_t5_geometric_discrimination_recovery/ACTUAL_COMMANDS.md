# T5 复现命令

独立研究工作区为 /home/jian/p64_r3_q11_r5_ws。使用原始公开 corridor_day 与 Leica 地图。输出路径应为空，重跑时使用新的目录。依赖 T4/T3 冻结的研究环境和历史公共数据，不读取自有传感器。

## 数据与编译

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source /opt/ros/noetic/setup.bash && source "$T5/common_env.sh" && python3 -u "$R1/extract_frames.py" "$BAG" "$R5/full_stream/track/trajectory.csv" "$OUT/scans" $(seq 1910 1969) $(seq 2420 2479)
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && python3 "$T3/prepare.py" tile "$R5/full_stream/track/trajectory.csv" run/assets/leica/20220222_corridor/merged_scan.pcd "$OUT/tiles" 300 1910 1920 1950 2420 2430 2470 && python3 "$T5/prepare_geometry.py" run/assets/leica/20220222_corridor/merged_scan.pcd "$R5/full_stream/track/trajectory.csv" "$R5/full_stream/visible_geometry.csv" "$R5/full_stream/track/diagnostics.csv" "$OUT/tiles" 1350 1740 3720 4215 1920 1950 2430 2470
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && bash "$T5/build_causal.sh" "$OUT/bin_full" && bash "$T5/build_probe.sh" /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime "$OUT/probe_final" && bash "$T5/build_densify.sh" /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime "$OUT/densify"
~~~

## 真实候选及连续恢复

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && mkdir -p "$OUT/probes_final" && for k in '1350 -1.85' '1740 1.05' '3720 -1.60' '4215 1.90' '1920 0' '1950 0' '2430 0' '2470 0'; do read -r f u <<< "$k"; case "$f" in 1350) s=run/t1_constraint_theory/scans/scan$f.pcd; tile=run/t3_strong_fine/tiles/tile$f.pcd;; 1740|3720) s=run/t3_strong_fine/scans/scan$f.pcd; tile=run/t3_strong_fine/tiles/tile$f.pcd;; 4215) s=run/t4_bias_aware/scans/scan$f.pcd; tile=run/t4_bias_aware/tiles/tile$f.pcd;; *) s="$OUT/scans/scan$f.pcd"; tile="$OUT/tiles/tile$f.pcd";; esac; env LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 "$OUT/probe_final" "$R5/ndt_map_v015.pcd" "$s" "$tile" "$OUT/tiles/tile${f}_10CM.pcd" "$OUT/tiles/tile${f}_RAW.pcd" "$OUT/tiles/context$f.tsv" "$OUT/probes_final/${f}_" "$f" "$u" || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && python3 "$T5/run_recovery.py" "$OUT/bin_full/causal" run/t3_strong_fine/window_1347 "$R5/ndt_map_v015.pcd" run/t3_strong_fine/tiles/tile1350.pcd "$OUT/replays/dev1347" --cases STATE:0 STATE:0.1 STATE:1.9 STATE:-1.9 OPTIMIZER:1.9 --jobs 5
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && for f in 1910 2420; do python3 "$T3/prepare.py" window "$R5/full_stream/track/trajectory.csv" run/t2_regional/sensor_audit/imu.csv "$OUT/scans" "$OUT/window_$f" "$f" "$((f+59))" && python3 "$T5/run_recovery.py" "$OUT/bin_full/causal" "$OUT/window_$f" "$R5/ndt_map_v015.pcd" "$OUT/tiles/tile$f.pcd" "$OUT/replays/test$f" --cases STATE:0 STATE:0.1 STATE:1.9 --jobs 5 || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && python3 "$T5/run_recovery.py" "$OUT/bin_full/causal" run/t3_strong_fine/window_normal "$R5/ndt_map_v015.pcd" run/t3_strong_fine/tiles/tile0.pcd "$OUT/replays/normal" --cases STATE:0 --warmup 0 --jobs 3
~~~

## 传感器、可视化与校验

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source /opt/ros/noetic/setup.bash && source "$T5/common_env.sh" && python3 "$T5/deskew_window.py" "$BAG" run/t2_regional/archive_audit.json "$R5/full_stream/track/trajectory.csv" "$OUT/deskew" 300 323
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && mkdir -p "$OUT/deskew_raw" && for n in $(seq 300 323); do ln -sfn "$PWD/$OUT/deskew/raw$n.pcd" "$OUT/deskew_raw/scan$n.pcd"; done && python3 "$T3/prepare.py" window "$R5/full_stream/track/trajectory.csv" run/t2_regional/sensor_audit/imu.csv "$OUT/deskew" "$OUT/window_deskew" 300 323 && python3 "$T3/prepare.py" window "$R5/full_stream/track/trajectory.csv" run/t2_regional/sensor_audit/imu.csv "$OUT/deskew_raw" "$OUT/window_deskew_raw" 300 323 && for n in $(seq 300 323); do ln -sfn "$PWD/$OUT/deskew/scan$n.pcd.origins" "$OUT/window_deskew/scan$n.pcd.origins"; done && for k in deskew_raw deskew; do python3 "$T5/run_recovery.py" "$OUT/bin_full/causal" "$OUT/window_$k" "$R5/ndt_map_v015.pcd" "$OUT/tiles/tile300.pcd" "$OUT/replays/$k" --cases STATE:0 --warmup 0 --jobs 3 || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && python3 "$T5/conditional_reference.py" "$OUT/replays" run/t2_regional/sensor_audit/scan_time.csv run/assets/official_corridor_day.txt run/assets/paloc_corridor_day.txt "$T5/CONDITIONAL_REFERENCE_SENSITIVITY.csv" && python3 "$T5/collect.py" "$OUT" "$T5" && python3 "$T5/figures.py" "$T5"
cd /home/jian/p64_r3_q11_r5_ws && bash docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery/ros_smoke.sh
~~~

有限加密、匹配物理半径和缓存一致性作为独立诊断。将上述候选命令的 1350、4215 两次运行加入环境变量 T5_MATCHED_RADIUS=1，并写入 run/t5_recovery/matched_radius。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && for f in 1350 4215; do p=run/t1_constraint_theory/scans/scan$f.pcd; if [ "$f" = 4215 ]; then p=run/t4_bias_aware/scans/scan$f.pcd; fi; env LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 "$OUT/densify" "$R5/ndt_map_v015.pcd" "$p" "$OUT/tiles/context$f.tsv" "$f" || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && bash "$T5/build_causal.sh" "$OUT/bin_cache" && python3 "$T5/run_recovery.py" "$OUT/bin_cache/causal" run/t3_strong_fine/window_1347 "$R5/ndt_map_v015.pcd" run/t3_strong_fine/tiles/tile1350.pcd "$OUT/cache_replay" --arms F --cases STATE:1.9 OPTIMIZER:1.9 --jobs 1
cd /home/jian/p64_r3_q11_r5_ws && export T5=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery && source "$T5/common_env.sh" && python3 "$T5/supplement.py" "$OUT" "$T5" && python3 "$T5/render_report.py" "$T5" && python3 "$T5/hash_artifacts.py" "$T5"
~~~
