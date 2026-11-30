# 构建、运行与回读

R2 独立工作区 /home/jian/p64_r3_q11_r2_ws。基准 c6e8679ed48fd8e1ef7859a28c9dfb7ef3758794。C++ 链接冻结 NDT 与 HDL UKF 构建物，Python 正向分支使用 Open3D 0.19 的 FPFH。所有步骤读取既有公开地图与 LiDAR、IMU，输出到 R2。复现时使用空的新输出目录，构建路径应为该目录下的 build。

```bash
cd /home/jian/p64_r3_q11_r2_ws && mkdir -p run/r2 && docs/p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling/build.sh run/r2/build
cd /home/jian/p64_r3_q11_r2_ws && docs/p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling/replay.sh run/r2
cd /home/jian/p64_r3_q11_r2_ws && OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 docs/p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling/frozen.py run/r2/fixed
cd /home/jian/p64_r3_q11_r2_ws/docs/p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OPENBLAS_NUM_THREADS=1 python3 evaluate_r2.py ../../run/r2 .
cd /home/jian/p64_r3_q11_r2_ws/docs/p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling && OPENBLAS_NUM_THREADS=1 python3 archive_pairs.py ../../run/r2 .
cd /home/jian/p64_r3_q11_r2_ws/docs/p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling && OPENBLAS_NUM_THREADS=1 python3 ray_crosscheck.py ../../run/r2/causal_R2_FINE/r2_55 /home/jian/p64_r3_q11_r1_ws/run/r1/raw/Hilti_55.npz /home/jian/p64_r3_q10_ws/run/r1/full_map/products/geometry_map.pcd FIRST_SURFACE_AUDIT.csv
cd /home/jian/p64_r3_q11_r2_ws/docs/p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling && pcl_viewer Hilti_55_returns.pcd Hilti_55_map_structures.pcd
```

点云证据来自 Hilti-Oxford Exp18 原始测距经旋转去畸变和已发布的 Sheldonian 地面扫图，衍生数据按 CC BY-NC-SA 3.0。Hilti 结构对应是未通过模式准入的首名候选的内点。IILABS 世界坐标对应保留在本地 run/r2，归档表公开索引、评分、残差和是否进入状态更新。

[Hilti 发布与许可](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022) · [FPFH 原文](https://doi.org/10.1109/ROBOT.2009.5152473)
