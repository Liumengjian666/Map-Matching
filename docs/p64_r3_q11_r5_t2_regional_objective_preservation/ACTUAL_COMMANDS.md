# 复现命令

复用 R5 原始公开录包、Leica 合并图、冻结 NDT 目标、原生轨迹以及 T1 原始扫描。材料均来自 FusionPortable。以下命令以独立科研工作区为起点。第一条命令创建实验环境文件。复现实验不会写入 R5/T1 路径。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && mkdir -p run/t2_regional && printf '%s\n' 'export T2=docs/p64_r3_q11_r5_t2_regional_objective_preservation' 'export T2RUN=run/t2_regional' 'export DATA=run/corridor_complete' 'export BAG=/home/jian/下载/20220216_corridor_day.bag.7z' 'export PROBE=run/t2_regional/bin/weighted_probe' 'export EXT=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime' 'export T1=run/t1_constraint_theory' 'export T2REF="$PWD/run/t2_regional/read/docs"' 'export PYTHONPATH="$T2REF/p64_r3_q11_r5_t1_constraint_preserving_theory:$T2REF/p64_r3_q11_r5_fusionportable_translational_degeneracy:$T2REF/p64_r3_q11_r4_map_guided_fine_geometry:$PYTHONPATH"' 'export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1' > run/t2_regional/r5_t2_env.sh
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && bash "$T2/bootstrap_references.sh" "$T2RUN/read" && bash "$T2/build_probe.sh" "$EXT" "$T2RUN/bin"
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/audit_archive.py" "$BAG" "$T2RUN/archive_audit.json"
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t2_regional/r5_t2_env.sh && python3 -u "$T2REF/p64_r3_q11_r5_t1_constraint_preserving_theory/extract_frames.py" "$BAG" "$DATA/full_stream/track/trajectory.csv" "$T2RUN/heldout_scans" 2030 2090 2150 4130 4200 4250
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t2_regional/r5_t2_env.sh && python3 -u "$T2/audit_sensor_stream.py" "$BAG" "$T2RUN/archive_audit.json" "$T2RUN/sensor_audit"
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/equivalence.py" "$PROBE" "$DATA/ndt_map_v015.pcd" "$DATA/full_stream/track/trajectory.csv" "$T1/scans" "$T1" "$T2RUN/equivalence"
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 -u "$T2/regional.py" "$PROBE" "$DATA/ndt_map_v015.pcd" "$DATA/full_stream/track/trajectory.csv" "$DATA/full_stream/visible_geometry.csv" "$T1/scans" "$T2RUN/development_final" 1350 0 1370 1410
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 -u "$T2/regional.py" "$PROBE" "$DATA/ndt_map_v015.pcd" "$DATA/full_stream/track/trajectory.csv" "$DATA/full_stream/visible_geometry.csv" "$T2RUN/heldout_scans" "$T2RUN/heldout_a" 2030 2090 2150
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 -u "$T2/regional.py" "$PROBE" "$DATA/ndt_map_v015.pcd" "$DATA/full_stream/track/trajectory.csv" "$DATA/full_stream/visible_geometry.csv" "$T2RUN/heldout_scans" "$T2RUN/heldout_b" 4130 4200 4250
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/native_association.py" "$PROBE" "$DATA/ndt_map_v015.pcd" "$T1/scans" "$T2RUN/heldout_scans" "$T2RUN/NATIVE_ASSOCIATION_COUNTS.csv" "$T2RUN/development_final" "$T2RUN/heldout_a" "$T2RUN/heldout_b"
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/equal_support.py" "$PROBE" "$DATA/ndt_map_v015.pcd" "$DATA/full_stream/track/trajectory.csv" "$T1/scans" "$T2RUN/heldout_scans" "$T2RUN/EQUAL_ACTUAL_SUPPORT.csv" "$T2RUN/development_final" "$T2RUN/heldout_a" "$T2RUN/heldout_b"
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/timing_pipeline.py" "$PROBE" "$DATA/ndt_map_v015.pcd" "$DATA/full_stream/track/trajectory.csv" "$T1/scans" "$T2RUN/pipeline" 1350 1370 1410
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/fine_refinement.py" "$T2RUN/development_final" run/assets/leica/20220222_corridor/merged_scan.pcd "$T1/scans" "$T2RUN/fine" 1350
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t2_regional/r5_t2_env.sh && python3 "$T2/deskew_probe.py" "$BAG" "$T2RUN/archive_audit.json" "$PROBE" "$DATA/ndt_map_v015.pcd" "$DATA/full_stream/track/trajectory.csv" "$T2RUN/deskew" 300
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/package_results.py" "$T2RUN" "$T2"
~~~

源码生成只接受与 T1 匹配的 ndt_omp.h 和 ndt_omp_impl.hpp SHA-256。打包脚本保留压缩的逐位姿样本和逐扫描时标。初始录包不重复发行。真实扫描、采样索引、优化终点和细结构对应可按以上命令重建。代表点 PCD 的 intensity 字段保存归一化权重。

补充合同与持出精修命令。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/fine_refinement.py" "$T2RUN/heldout_b" run/assets/leica/20220222_corridor/merged_scan.pcd "$T2RUN/heldout_scans" "$T2RUN/fine" 4200
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/reference_contract_probe.py" "$PROBE" "$DATA/ndt_map_v015.pcd" "$DATA/full_stream/track/trajectory.csv" run/assets "$T1/scans" "$T2RUN/heldout_scans" "$T2RUN/reference_frame" 0 1350 1370 1410 2030 2090 2150 4130 4200
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && source run/t2_regional/r5_t2_env.sh && python3 "$T2/time_discontinuity_probe.py" "$BAG" "$T2RUN/archive_audit.json" "$T2RUN/TIME_DISCONTINUITY_RAW.csv" 30 47 67 84 149
cd /home/jian/p64_r3_q11_r5_ws && source run/t2_regional/r5_t2_env.sh && python3 "$T2/summarize_sensor.py" "$T2RUN/sensor_audit" "$DATA/full_stream/track/trajectory.csv" "$T2/SENSOR_STREAM_SUMMARY.json"
~~~
