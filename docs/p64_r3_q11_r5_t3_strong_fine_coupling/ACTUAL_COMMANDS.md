# 可复现命令

在 /home/jian/p64_r3_q11_r5_ws 执行。复用 T2 已获取的官方公开录包、冻结基础地图、完整传感器审计、R5 轨迹以及已构建原生加权探针。所有新增资产存入 run/t3_strong_fine。R4 生成的科研 C++ 和 Q10-B 的 tracker.o 来自冻结公共基线构建，T3 只在独立工作目录重新编译。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && mkdir -p run/t3_strong_fine && printf '%s\n' 'export T3=docs/p64_r3_q11_r5_t3_strong_fine_coupling' 'export OUT=run/t3_strong_fine' 'export R5=run/corridor_complete' 'export T1=run/t1_constraint_theory' 'export T2=run/t2_regional' 'export BAG=/home/jian/下载/20220216_corridor_day.bag.7z' 'export R1="$PWD/run/t2_regional/read/docs/p64_r3_q11_r5_t1_constraint_preserving_theory"' 'export R2="$PWD/run/t3_strong_fine/read/docs/p64_r3_q11_r5_t2_regional_objective_preservation"' 'export RH="$PWD/run/t2_regional/read/docs/p64_r3_q11_r5_fusionportable_translational_degeneracy"' 'export PYTHONPATH="$R2:$R1:$RH:$PWD/docs/p64_r3_q11_r4_map_guided_fine_geometry:$PWD/run/t2_regional/read/docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination:$PYTHONPATH"' 'export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1' > run/t3_strong_fine/env.sh
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && mkdir -p "$R2" && for f in fixture.py representatives.py audit_sensor_stream.py deskew_probe.py; do git show "8427c9e3:docs/p64_r3_q11_r5_t2_regional_objective_preservation/$f" > "$R2/$f" || exit; done
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && bash "$T3/build_profile.sh" /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime "$OUT/profile" && bash "$T3/build_causal.sh" "$OUT/bin"
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t3_strong_fine/env.sh && python3 -u "$R1/extract_frames.py" "$BAG" "$R5/full_stream/track/trajectory.csv" "$OUT/scans" $(seq 1347 1370) $(seq 1467 1490) 1500 1620 1740 3720
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t3_strong_fine/env.sh && python3 -u "$R1/extract_frames.py" "$BAG" "$R5/full_stream/track/trajectory.csv" "$OUT/normal_scans" $(seq 0 11)
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && python3 "$T3/prepare.py" tile "$R5/full_stream/track/trajectory.csv" run/assets/leica/20220222_corridor/merged_scan.pcd "$OUT/tiles" 0 1350 1470 1500 1620 1740 3720
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && python3 -u "$T3/conditional.py" "$T2/bin/weighted_probe" "$OUT/profile" "$R5/ndt_map_v015.pcd" "$R5/full_stream/track/trajectory.csv" "$R5/full_stream/visible_geometry.csv" "$T1/scans" "$OUT/dev" 1350 1370 1410 0
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && python3 -u "$T3/conditional.py" "$T2/bin/weighted_probe" "$OUT/profile" "$R5/ndt_map_v015.pcd" "$R5/full_stream/track/trajectory.csv" "$R5/full_stream/visible_geometry.csv" "$OUT/scans" "$OUT/test" 1500 1620 1740 && python3 -u "$T3/conditional.py" "$T2/bin/weighted_probe" "$OUT/profile" "$R5/ndt_map_v015.pcd" "$R5/full_stream/track/trajectory.csv" "$R5/full_stream/visible_geometry.csv" "$OUT/scans" "$OUT/test_final" 3720
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && python3 -u "$T3/fine_offline.py" "$OUT/dev" "$T1/scans/scan1350.pcd" "$OUT/tiles/tile1350.npz" "$OUT/fine" 1350 && for f in 1500 1620 1740 3720; do p=test; if [ "$f" = 3720 ]; then p=test_final; fi; python3 -u "$T3/fine_offline.py" "$OUT/$p" "$OUT/scans/scan$f.pcd" "$OUT/tiles/tile$f.npz" "$OUT/fine" "$f" || exit; done
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && python3 -u "$T3/ordering_repair.py" "$OUT/profile" "$R5/ndt_map_v015.pcd" "$T1/scans" "$OUT/scans" "$OUT/ordering_final.csv" "$OUT/dev" "$OUT/test" "$OUT/test_final"
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t3_strong_fine/env.sh && for beg in 1347 1467; do end=$((beg+23)); python3 "$T3/prepare.py" window "$R5/full_stream/track/trajectory.csv" "$T2/sensor_audit/imu.csv" "$OUT/scans" "$OUT/window_$beg" "$beg" "$end" --bag || exit; done
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && python3 "$T3/prepare.py" window "$R5/full_stream/track/trajectory.csv" "$T2/sensor_audit/imu.csv" "$OUT/normal_scans" "$OUT/window_normal" 0 11 && python3 "$T3/run_causal.py" "$OUT/bin/causal" "$OUT/window_normal" "$R5/ndt_map_v015.pcd" "$OUT/tiles/tile0.pcd" "$OUT/causal_0" A D
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && python3 -u "$T3/run_causal.py" "$OUT/bin/causal" "$OUT/window_1347" "$R5/ndt_map_v015.pcd" "$OUT/tiles/tile1350.pcd" "$OUT/causal_1347" A B C D E F G && python3 -u "$T3/run_causal.py" "$OUT/bin/causal" "$OUT/window_1467" "$R5/ndt_map_v015.pcd" "$OUT/tiles/tile1470.pcd" "$OUT/causal_1467" A B C D E F G
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t3_strong_fine/env.sh && python3 "$T3/deskew_integrity.py" "$BAG" "$T2/archive_audit.json" "$T2/bin/weighted_probe" "$R5/ndt_map_v015.pcd" "$R5/full_stream/track/trajectory.csv" "$OUT/deskew" 43
cd /home/jian/p64_r3_q11_r5_ws && bash docs/p64_r3_q11_r5_t3_strong_fine_coupling/ros_smoke.sh
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && python3 "$T3/package_results.py" "$OUT" "$T3"
~~~

所有实际定位记录包含重新计算的 NDT、IMU 和 UKF 状态。ROS bag 是从指定公开短窗的真实有效 XYZI 和真实 IMU 消息值重封装，时间戳保持不变。重封装删掉了未用于本次在线回放的逐点时间、ring 等字段。验收没有使用已有位姿文件代替 ROS 计算。

单次空间组内置换修复的连续回放。该版本只激活 E_S，保留 E、F 原始结果。在已见窗口中复验连续工程行为，独立条件剖面 3720 在方法冻结后运行。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && source run/t3_strong_fine/env.sh && bash "$T3/build_causal.sh" "$OUT/bin_repair" && python3 "$T3/run_causal.py" "$OUT/bin_repair/causal" "$OUT/window_1347" "$R5/ndt_map_v015.pcd" "$OUT/tiles/tile1350.pcd" "$OUT/causal_1347" E_S && python3 "$T3/run_causal.py" "$OUT/bin_repair/causal" "$OUT/window_1467" "$R5/ndt_map_v015.pcd" "$OUT/tiles/tile1470.pcd" "$OUT/causal_1467" E_S
~~~
