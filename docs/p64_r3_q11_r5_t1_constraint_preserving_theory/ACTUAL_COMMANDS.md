# 复现命令

复用 FusionPortable R5 的官方公开录包、独立地图、冻结轨迹和本机 PCL_OMP。下面每行可独立执行。初始资产见 R5 数据记录。原始录包、本机工作区及全量点云保留在原路径。

```bash
cd /home/jian/p64_r3_q11_r5_ws && mkdir -p run/t1_constraint_theory
cd /home/jian/p64_r3_q11_r5_ws && bash docs/p64_r3_q11_r5_t1_constraint_preserving_theory/build_probe.sh /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime run/t1_constraint_theory/native_probe_v2
cd /home/jian/p64_r3_q11_r5_ws && python3 -u docs/p64_r3_q11_r5_t1_constraint_preserving_theory/extract_frames.py /home/jian/下载/20220216_corridor_day.bag.7z run/corridor_complete/full_stream/track/trajectory.csv run/t1_constraint_theory/scans 0 300 1350 1360 1370 1380 1390 1400 1410
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u docs/p64_r3_q11_r5_t1_constraint_preserving_theory/experiment.py run/t1_constraint_theory/native_probe_v2 run/corridor_complete/ndt_map_v015.pcd run/t1_constraint_theory/scans run/corridor_complete/full_stream/track/trajectory.csv run/t1_constraint_theory/early --physical run/corridor_complete/full_stream/visible_geometry.csv --frames 0 300 1350 1360 1370 1380
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u docs/p64_r3_q11_r5_t1_constraint_preserving_theory/experiment.py run/t1_constraint_theory/native_probe_v2 run/corridor_complete/ndt_map_v015.pcd run/t1_constraint_theory/scans run/corridor_complete/full_stream/track/trajectory.csv run/t1_constraint_theory/late --physical run/corridor_complete/full_stream/visible_geometry.csv --frames 1390 1400 1410
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_t1_constraint_preserving_theory/verify_theory.py run/t1_constraint_theory/results run/corridor_complete/ndt_map_v015.pcd --raw-map run/assets/leica/20220222_corridor/merged_scan.pcd
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_t1_constraint_preserving_theory/audit.py run/corridor_complete run/t1_constraint_theory docs/p64_r3_q11_r5_t1_constraint_preserving_theory
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_t1_constraint_preserving_theory/plot_evidence.py run/corridor_complete run/t1_constraint_theory docs/p64_r3_q11_r5_t1_constraint_preserving_theory
```

已归档第 1350 帧真实原始扫描的随机抽样、NDT 完整源池、D5 保留 ID、真实目标地图裁剪和地图位姿。其他帧的原始 XYZI、时间数据和实际选点索引在 `run/t1_constraint_theory`，可由以上命令重新提取。保存模型假设、输入参考和完整的原始回放命令均来自 R5。GitHub 发布时只归档精简位姿、样本和校验信息。

| 冻结头文件 | SHA-256 |
|---|---|
| ndt_omp.h | `69b62312c2c7bc5dc605c0dfd267ee0e1f1c12a69d10e673de2213427ddbc556` |
| ndt_omp_impl.hpp | `2911cd75bf11e8674ffe72c411466abf99705204062b5f86cb71d7eb78cdb80d` |
| voxel_grid_covariance_omp.h | `cc4bdccae332d7b464bc505a3dd28a9c856c8f7be286ba7f5d271ea2e7fb78e4` |
| voxel_grid_covariance_omp_impl.hpp | `4f71cc8e59c9401cac97cd18501253c02dbfa1f84a689b88f9842994fab228d1` |

原生重新匹配计时复核另行编译并沿用相同样本索引。

```bash
cd /home/jian/p64_r3_q11_r5_ws && bash docs/p64_r3_q11_r5_t1_constraint_preserving_theory/build_probe.sh /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime run/t1_constraint_theory/native_probe_timed && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_t1_constraint_preserving_theory/time_native.py run/t1_constraint_theory/native_probe_timed run/corridor_complete/ndt_map_v015.pcd run/t1_constraint_theory docs/p64_r3_q11_r5_t1_constraint_preserving_theory
```
