# 复现与查看实测数据

从 Q11 远端基准 4da0c22b4a44b3b402acdecb412bd9f36a73c732 派生的独立工作区为 /home/jian/p64_r3_q11_r1_ws。公开录包、冻结 Q11 候选、原生 NDT 编译产物及 IMU/UKF 对照按既有绝对路径读取。各实验运行不覆盖历史资产。下面的 shell 命令各占一行。

```bash
cd /home/jian/p64_r3_q11_r1_ws && OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 python3 docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination/support_replay.py /home/jian/p64_r3_q11_ws/run/q11/final run/r1/regression && cmp run/r1/regression/SUPPORT_FACTORIAL_BLIND.csv /home/jian/p64_r3_q11_ws/run/q11/support/SUPPORT_FACTORIAL_BLIND.csv
cd /home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry && OPENBLAS_NUM_THREADS=1 python3 synthetic_rays.py ../../run/r1/dev dev && OPENBLAS_NUM_THREADS=1 python3 synthetic_rays.py ../../run/r1/holdout holdout
cd /home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OPENBLAS_NUM_THREADS=1 python3 raw_hilti.py ../../run/r1/raw
cd /home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry && env LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0 LD_LIBRARY_PATH=/opt/ros/noetic/lib OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 real_replay.py ../../run/r1/real_final ../../run/r1/raw /home/jian/p64_r3_q11_ws/run/q11/native.so
cd /home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry && env LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0 LD_LIBRARY_PATH=/opt/ros/noetic/lib OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 strong_benchmark.py /home/jian/p64_r3_q11_ws/run/q11/native.so ../../run/r1/strong
cd /home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry && OPENBLAS_NUM_THREADS=1 python3 geode_diagnostic.py ../../run/r1/geode && OPENBLAS_NUM_THREADS=1 python3 refinement.py ../../run/r1/holdout ../../run/r1/refinement.csv
cd /home/jian/p64_r3_q10_ws && env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0 run/q10b/build_control_retry/trace run/r1/qualified/input100 run/r1/full_map/products/map.pcd /home/jian/p64_r3_q11_r1_ws/run/r1/causal_B B -1 20 S3 docs/p64_r3_q10_b_real_failure_fine_geometry/continuous_geometry.py
cd /home/jian/p64_r3_q10_ws && env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0 run/q10b/build_control_retry/trace run/r1/qualified/input100 run/r1/full_map/products/map.pcd /home/jian/p64_r3_q11_r1_ws/run/r1/causal_Q10B_ICP_CONTROL Q10B_ICP_CONTROL -1 20 S3 docs/p64_r3_q10_b_real_failure_fine_geometry/continuous_geometry.py
cd /home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry && OPENBLAS_NUM_THREADS=1 python3 first_surface_audit.py ../../run/r1/raw FIRST_SURFACE_OFFLINE_AUDIT.csv
cd /home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OPENBLAS_NUM_THREADS=1 python3 summarize.py ../../run/r1 .
cd /home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry && OPENBLAS_NUM_THREADS=1 python3 verify_outputs.py .
```

## 射线状态与点云

```bash
pcl_viewer /home/jian/p64_r3_q11_r1_ws/run/r1/real_final/vis/Hilti_55_match.pcd /home/jian/p64_r3_q11_r1_ws/run/r1/real_final/vis/Hilti_55_occluded.pcd /home/jian/p64_r3_q11_r1_ws/run/r1/real_final/vis/Hilti_55_unknown.pcd
pcl_viewer /home/jian/p64_r3_q11_r1_ws/run/r1/real_final/vis/Hilti_55_S2_strong.pcd /home/jian/p64_r3_q11_r1_ws/run/r1/real_final/vis/Hilti_55_S2_removed.pcd /home/jian/p64_r3_q11_r1_ws/run/r1/real_final/vis/Hilti_55_candidate_centers.pcd
pcl_viewer /home/jian/p64_r3_q11_r1_ws/run/r1/holdout/vis/C1_actual_detail.pcd /home/jian/p64_r3_q11_r1_ws/run/r1/holdout/vis/C1_conflict.pcd /home/jian/p64_r3_q11_r1_ws/run/r1/holdout/vis/C1_match.pcd
```

证据包的 Hilti NPZ 含每束时刻、原点、方向、测距、候选位姿和状态。合成射线用 TSV，状态编码 0 UNKNOWN、1 MATCH、2 CONFLICT、3 OCCLUDED。证据包的已确认冲突来自合成控制，实景只有不认证的冲突提议。IILABS 与 GEODE 点云留在本地公开数据复现路径。Hilti 衍生数据来自 Zhang 等人的 Hilti-Oxford Exp18 与 Sheldonian 扫图，按 CC BY-NC-SA 3.0 许可分发，包含曲面裁切、旋转去畸变、候选变换与选点。ROS1 增强入口为 NOT_RUN。

[Hilti 官方发布与许可](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022) · [Hilti-Oxford 原文](https://doi.org/10.1109/LRA.2022.3226077) · [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/)

从交付目录解包并查看持出凸起的真实模拟冲突点。

```bash
mkdir -p /tmp/p64_q11r1_control && tar -xzf synthetic_ray_evidence.tar.gz -C /tmp/p64_q11r1_control && pcl_viewer /tmp/p64_q11r1_control/C1_actual_detail.pcd /tmp/p64_q11r1_control/C1_conflict.pcd
```
