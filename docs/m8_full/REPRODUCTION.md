# 运行与复现

使用本研究工作区根目录，保持上一轮 M8/T11/C++ 编译和 ROS Noetic 依赖所在路径。从准备后的同一只读地图和有序输入创建每个方法的一次状态。完整 Boreas GICP 使用冻结 PCL 参数和可选的精确无对应 AABB 守卫。守卫只在严格证明无点对可能满足 1 m 对应距离时跳过 PCL；其余扫描执行原始 PCL GICP。守卫与未优化 PCL 重叠的前 1,351 帧逐状态等价，记录见 GICP_GUARD_EQUIVALENCE.csv。此守卫不修改目标、滤波或地图观测准入。复现完整流程请用新的输出缓存目录，避免覆盖本轮已归档轨迹。

## Boreas 本地准备与全程执行

前一轮已经取得的官方 CSV、标定、原始 IMU 与193帧缓存复用。objects.tsv 列出精确 9827 个对象、版本 ETag 和字节。分批下载的原始点包经长度/校验及原子改名才可供读取。运行环境的完整 GET 会间歇在约1.2 MB处被截断；发生 `IncompleteRead` 时使用 `fetch_ranges.py`，每个1,000,000 B HTTP Range 独立核验 Content-Range、ETag 和长度，完成后核验对象总长度及单段 ETag 可用时的 MD5，再原子改名。已有有效对象自动跳过，部分范围文件可续传。目标地图冻结后可设置 M8_STREAM_A=1 让原生 NDT 顺序消费已就绪扫描。每扫描等待单列，核心与活跃端到端计时不含资产等待，进程总墙钟频率包含等待。后续臂使用同一个已经完整的扫描缓存。以下每行可单独执行，准备任务可以在下载进行时预处理。

```bash
bash docs/m8_full/build.sh
python3 docs/m8_full/fetch.py /media/jian/HIKVISION/M8_Boreas_Full /home/jian/m8_supplement_ws/run/asset_probes 80
python3 docs/m8_full/fetch_ranges.py /media/jian/HIKVISION/M8_Boreas_Full --workers 32
python3 docs/m8_full/prepare.py /media/jian/HIKVISION/M8_Boreas_Full /home/jian/m8_supplement_ws/run/asset_probes /media/jian/HIKVISION/M8_Boreas_Full/replay map
python3 docs/m8_full/prepare.py /media/jian/HIKVISION/M8_Boreas_Full /home/jian/m8_supplement_ws/run/asset_probes /media/jian/HIKVISION/M8_Boreas_Full/replay scans
M8_STREAM_A=1 bash docs/m8_full/run_boreas_full.sh /media/jian/HIKVISION/M8_Boreas_Full /home/jian/m8_supplement_ws/run/asset_probes
```

完整 Boreas 基线须先构建 exact-AABB-guard 版本，再运行统一脚本。脚本会完整运行 A 与 GICP、严格评价参考，然后依照冻结门槛检查是否允许采样；本轮 A 有严重事件，所以采样臂按协议不会执行。请将 CACHE_ROOT 和 META_ROOT 替换为具有完整对象清单和已准备地图的全新数据目录，不要指向现有结果目录。

```bash
M8_GICP_EXACT_AABB_GUARD=1 bash docs/m8_full/build.sh
bash docs/m8_full/run_boreas_full.sh /media/jian/HIKVISION/M8_Boreas_Full /home/jian/m8_supplement_ws/run/asset_probes
python3 docs/m8_full/collect.py /media/jian/HIKVISION/M8_Boreas_Full /media/jian/HIKVISION/M8_FP_Corridor
```

## FusionPortable Corridor

官方完整32.24 GB原包位置沿用此前资料。本地 SSD 只存实验解码的 XYZ/I，外盘存输出。官方参考只给一个初始化和离线评估。固定姿态与包源见合同。

```bash
/usr/bin/python3 docs/m8_full/fp_prepare.py /home/jian/下载/20220216_corridor_day.bag.7z /home/jian/p64_r3_q11_r5_ws/run/assets/official_corridor_day.txt /home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd run/fp_complete
for arm in A GICP; do bash docs/m8_full/run_case.sh run/fp_complete /home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd "/media/jian/HIKVISION/M8_FP_Corridor/baselines/$arm" "$arm" "$(wc -l < run/fp_complete/scans.tsv)" || exit; done
/usr/bin/python3 docs/m8_full/evaluate.py FusionPortable run/fp_complete /home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd /home/jian/p64_r3_q11_r5_ws/run/assets/official_corridor_day.txt /media/jian/HIKVISION/M8_FP_Corridor/baselines /media/jian/HIKVISION/M8_FP_Corridor/metrics A GICP
python3 docs/m8_full/collect.py /media/jian/HIKVISION/M8_Boreas_Full /media/jian/HIKVISION/M8_FP_Corridor
```

完整度由轨迹时标与输入逐项相等、每扫描至多一次校正、运行器声明数量和进程退出码共同验证。采样对照所有方法使用同一编译物、8线程 NDT 和相同 OMP/BLAS 设置。样本不足或运行终止，不纳入全段误差表。

图表可以用以下单行命令从完整指标回执重建：

```bash
python3 docs/m8_full/plot.py Boreas /media/jian/HIKVISION/M8_Boreas_Full/replay/map.pcd /home/jian/m8_supplement_ws/run/asset_probes/boreas-2021-04-08-12-44_lidar_poses.csv /media/jian/HIKVISION/M8_Boreas_Full/metrics docs/m8_full
python3 docs/m8_full/plot.py FusionPortable /home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd /home/jian/p64_r3_q11_r5_ws/run/assets/official_corridor_day.txt /media/jian/HIKVISION/M8_FP_Corridor/metrics docs/m8_full
```
