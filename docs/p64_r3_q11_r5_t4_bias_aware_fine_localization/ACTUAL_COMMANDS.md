# 实际命令

在 /home/jian/p64_r3_q11_r5_ws 执行。run/t4_bias_aware 保存本轮中间结果，T3 与 T2 的基础图、先验地图、轨迹及构建依赖沿用其冻结版本。重复运行前使用新的输出子目录以保留原运行日志。

## 编译、冻结对照及数据准备

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && mkdir -p "$OUT/probes" "$OUT/probes_final" "$OUT/scans" && bash "$T4/build_causal.sh" "$OUT/bin_timed" && bash "$T4/build_probe.sh" /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime "$OUT/probe_roi"
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && source /opt/ros/noetic/setup.bash && python3 -u "$R1/extract_frames.py" "$BAG" "$R5/full_stream/track/trajectory.csv" "$OUT/scans" $(seq 2040 2057) $(seq 4215 4232) 4200
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && python3 "$T3/prepare.py" tile "$R5/full_stream/track/trajectory.csv" run/assets/leica/20220222_corridor/merged_scan.pcd "$OUT/tiles" 2040 4215 4200
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && python3 "$T4/probe_context.py" "$R5/full_stream/track/trajectory.csv" "$R5/full_stream/visible_geometry.csv" "$OUT/probes" 2040 4200 4215 && for f in 1350 1500 1620 1740 3720; do part=test; if [ "$f" = 1350 ]; then part=dev; elif [ "$f" = 3720 ]; then part=test_final; fi; python3 -c 'import json,sys; x=json.load(open(sys.argv[1])); print(*(x["pose"]+x["axis"]))' "run/t3_strong_fine/$part/f$f/context.json" > "$OUT/probes/$f.txt" || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && source /opt/ros/noetic/setup.bash && for f in 2040 4215; do python3 "$T3/prepare.py" window "$R5/full_stream/track/trajectory.csv" run/t2_regional/sensor_audit/imu.csv "$OUT/scans" "$OUT/window_$f" "$f" "$((f+17))" --bag || exit; done
~~~

## 真实剖面、历史原偏移复验与连续定位

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && for f in 1350 1500 1620 1740 2040 3720 4200 4215; do case "$f" in 1350) scan=run/t1_constraint_theory/scans/scan$f.pcd; tile=run/t3_strong_fine/tiles/tile$f.pcd;; 4200) scan=run/t2_regional/heldout_scans/scan$f.pcd; tile="$OUT/tiles/tile$f.pcd";; 2040|4215) scan="$OUT/scans/scan$f.pcd"; tile="$OUT/tiles/tile$f.pcd";; *) scan=run/t3_strong_fine/scans/scan$f.pcd; tile=run/t3_strong_fine/tiles/tile$f.pcd;; esac; env LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 "$OUT/probe_roi" "$R5/ndt_map_v015.pcd" "$scan" "$tile" "$OUT/probes/$f.txt" "$OUT/probes_final/${f}_" "$f" || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && for f in 2040 4215; do python3 "$T4/run_causal_t4.py" "$OUT/bin_timed/causal" "$OUT/window_$f" "$R5/ndt_map_v015.pcd" "$OUT/tiles/tile$f.pcd" "$OUT/causal_roi_$f" A B C D E F G || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && for f in 1347 1467 normal; do case "$f" in 1347) t=1350; arms="A B C D E F G";; 1467) t=1470; arms="A B C D E F G";; normal) t=0; arms="A B D F G";; esac; python3 "$T4/run_causal_t4.py" "$OUT/bin_timed/causal" "run/t3_strong_fine/window_$f" "$R5/ndt_map_v015.pcd" "run/t3_strong_fine/tiles/tile$t.pcd" "$OUT/causal_roi_$f" $arms || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && bash "$T4/build_historical_pair.sh" /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime "$OUT/historical_pair" && for v in '1350 -1.85' '1740 1.05' '3720 -1.60'; do read -r f u <<< "$v"; scan=run/t3_strong_fine/scans/scan$f.pcd; if [ "$f" = 1350 ]; then scan=run/t1_constraint_theory/scans/scan$f.pcd; fi; env LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 "$OUT/historical_pair" "$R5/ndt_map_v015.pcd" "$scan" "run/t3_strong_fine/tiles/tile$f.pcd" "$OUT/probes/$f.txt" "$f" "$u" || exit; done
~~~

## 数值与时标诊断

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && python3 "$T4/numeric.py" "$T4/BIAS_VARIANCE_NUMERICAL_VALIDATION.csv" && bash "$T4/build_exact_check.sh" /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime "$OUT/check_exact" && env LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 "$OUT/check_exact"
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && source /opt/ros/noetic/setup.bash && python3 "$T4/imu_clock_check.py" "$BAG" "$OUT/imu_clock.json" && python3 "$T4/deskew_clock.py" "$BAG" run/t2_regional/archive_audit.json run/t2_regional/bin/weighted_probe "$R5/ndt_map_v015.pcd" "$R5/full_stream/track/trajectory.csv" "$OUT/clock_deskew" "$OUT/imu_clock.json" 300 302
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && python3 "$T4/reference_receipt.py" run/t2_regional/sensor_audit/scan_time.csv run/assets/official_corridor_day.txt run/assets/paloc_corridor_day.txt "$T4/REFERENCE_PROVENANCE_DIAGNOSTICS.csv"
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && for f in 1350 1740 3720 4200; do scan=run/t3_strong_fine/scans/scan$f.pcd; tile=run/t3_strong_fine/tiles/tile$f.npz; if [ "$f" = 1350 ]; then scan=run/t1_constraint_theory/scans/scan$f.pcd; elif [ "$f" = 4200 ]; then scan=run/t2_regional/heldout_scans/scan$f.pcd; tile="$OUT/tiles/tile$f.npz"; fi; python3 "$T4/frozen_r4_pairs.py" "$scan" "$tile" "$OUT/probes_final/${f}_bank.csv" "$OUT/probes_final/${f}_r4_pair.csv" || exit; done
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && source "$T4/common_env.sh" && python3 "$T4/analyze_bias.py" "$OUT/probes_final" "$T4/BILATERAL_BLOCK_DIAGNOSTICS.csv" && python3 "$T4/package_t4.py" "$OUT" "$T4" && python3 "$T4/figures_t4.py" "$T4"
~~~

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T4=docs/p64_r3_q11_r5_t4_bias_aware_fine_localization && python3 "$T4/render_report.py" "$T4" && python3 "$T4/hash_artifacts.py" "$T4"
~~~
