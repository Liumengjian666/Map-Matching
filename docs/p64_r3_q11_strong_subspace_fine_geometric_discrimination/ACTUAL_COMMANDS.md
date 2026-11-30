# 实际编译、运行与可视化

冻结基准 175dfabaf315627c9387c8e424bce1a685e77937。继承 Q10-A-R1 的 NDT 目标地图、PCL、DIRECT7、NDT_OMP 和公开数据资产。所有运行目录独立于稳定工程。

```bash
cd /home/jian/p64_r3_q11_ws && mkdir -p run/q11 && docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination/build.sh run/q11/native.so
cd /home/jian/p64_r3_q11_ws && /usr/bin/time -v docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination/replay_fixed.sh run/q11/native.so run/q11/final
cd /home/jian/p64_r3_q11_ws && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination/evaluate.py run/q11/final run/q11/eval
cd /home/jian/p64_r3_q11_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination/geometry_diagnostics.py run/q11/diagnostic
cd /home/jian/p64_r3_q11_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination/support_replay.py run/q11/final run/q11/support
cd /home/jian/p64_r3_q11_ws && env LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0 LD_LIBRARY_PATH=/opt/ros/noetic/lib OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination/preservation_followup.py run/q11/native.so run/q11/followup
cd /home/jian/p64_r3_q11_ws && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination/archive_results.py run/q11 docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination
pcl_viewer /home/jian/p64_r3_q11_ws/run/q11/final/visuals/Hilti_55_map.pcd /home/jian/p64_r3_q11_ws/run/q11/final/visuals/Hilti_55_scan.pcd /home/jian/p64_r3_q11_ws/run/q11/final/visuals/Hilti_55_hypotheses.pcd
pcl_viewer /home/jian/p64_r3_q11_ws/run/q11/final/visuals/W1_-0.30_strong.pcd /home/jian/p64_r3_q11_ws/run/q11/final/visuals/W1_-0.30_removed.pcd /home/jian/p64_r3_q11_ws/run/q11/final/visuals/W1_-0.30_correspondence_target.pcd
pcl_viewer /home/jian/p64_r3_q11_ws/run/q11/diagnostic/visuals/GEODE_G2_scan.pcd /home/jian/p64_r3_q11_ws/run/q11/diagnostic/visuals/GEODE_G2_structure_proposals.pcd
```

可从本目录的 Hilti 点云证据包解出点云。命令需在本文件所在目录执行。

```bash
mkdir -p /tmp/p64_q11_hilti_review && tar -xzf hilti_frame55_pcd.tar.gz -C /tmp/p64_q11_hilti_review && pcl_viewer /tmp/p64_q11_hilti_review/Hilti_55_map.pcd /tmp/p64_q11_hilti_review/Hilti_55_scan.pcd /tmp/p64_q11_hilti_review/Hilti_55_hypotheses.pcd
```

Hilti 点云、对应和轨迹图来自 Zhang 等人的 Hilti-Oxford Exp18 和 Sheldonian 独立扫图。衍生资产采用 CC BY-NC-SA 3.0，已进行局部裁剪、几何变换、可视化抽样或选择。图中的 PCA 匹配是结构提议。IILABS 与 GEODE 的点云样本留在本地，可从对应公开资产按上述命令复现。轨迹图的原生及 ICP 轨迹继承自 Q10-B。Q11 的 V1 ROS1 在线入口和连续定位为 NOT_RUN。

[Hilti 官方发布与许可](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022) · [Hilti-Oxford 原文](https://doi.org/10.1109/LRA.2022.3226077) · [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/) · [GEODE 官方发布](https://github.com/PengYu-Team/GEODE_dataset)
