# 已执行与条件复现命令

500 帧点面 ICP 与三种距离下的方向诊断。

```bash
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/pointplane_corridor.py /dev/shm/fp_r5/restored_input500 run/corridor_complete/ndt_map_v015.pcd run/corridor_complete/trajectory.csv run/corridor_complete/pointplane_new
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/summarize_corridor.py run/corridor_complete run/assets run/corridor_complete/summary
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/audit_r4_pair.py run/corridor_complete run/corridor_complete/pair_frame200_R5_new /home/jian/p64_r3_q11_r4_ws/docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination
```

量产回放采用同一研究版 NDT/UKF。编译所用的上一阶段 `research_pipeline.cpp` 仅移除 1200 帧冒烟上限，仍检查扫描时序。有界输入缓存按已输出的帧号回收已读点云。

```bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && OPENBLAS_NUM_THREADS=1 python3 -u docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/stream_full_baseline.py /home/jian/下载/20220216_corridor_day.bag.7z run/assets/bag.metadata.sparse.7z run/assets/official_corridor_day.txt run/corridor_complete/full_stream_new run/corridor_complete/research_full run/corridor_complete/ndt_map_v015.pcd
```

2026-12-04 使用已下载的完整归档。流式定位输入直接写入内存盘，校验过程只读取压缩包。

```bash
sha256sum /home/jian/下载/20220216_corridor_day.bag.7z
/tmp/p7zip-local/root/usr/lib/p7zip/7z t /home/jian/下载/20220216_corridor_day.bag.7z
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/prepare_prefix_replay.py /home/jian/下载/20220216_corridor_day.bag.7z run/assets/bag.metadata.sparse.7z run/assets/official_corridor_day.txt /dev/shm/fp_r5/complete_input500 --frames 500 --direct
cd /home/jian/p64_r3_q11_r5_ws && OMP_NUM_THREADS=1 LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 /home/jian/p64_r3_q10_ws/run/r1/equiv_build/research /dev/shm/fp_r5/complete_input500 /dev/shm/fp_r5/map.pcd /dev/shm/fp_r5/complete_replay500 A -1 0 S0 /dev/null
```

2026-12-03 使用正在下载的走廊录包前缀准备 250 帧离线试跑。下列路径对应本机当时的 Chrome 临时文件、内存盘和现有研究版基线。使用新的输出目录复跑。

```bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/prepare_prefix_replay.py '/home/jian/下载/未确认 522705.crdownload' run/assets/bag.metadata.sparse.7z run/assets/official_corridor_day.txt /dev/shm/fp_r5/replay_input250 --frames 250
cd /home/jian/p64_r3_q11_r5_ws && OMP_NUM_THREADS=1 LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 /home/jian/p64_r3_q10_ws/run/r1/equiv_build/research /dev/shm/fp_r5/replay_input250 /dev/shm/fp_r5/map.pcd /dev/shm/fp_r5/replay250 A -1 0 S0 /dev/null
```

试跑目标图来自 Leica 合并 PCD。按文件顺序每 12 点抽取一条，剔除非法数值后在 0.15 m 体素内保留首点，得到 270,505 点。该地图和中间传感器文件存于内存盘。

已执行双参考比较及 Python 编译检查。

```bash
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/compare_references.py run/assets/official_corridor_day.txt run/assets/paloc_corridor_day.txt docs/p64_r3_q11_r5_fusionportable_translational_degeneracy
cd /home/jian/p64_r3_q11_r5_ws && python3 -m py_compile docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/*.py
```

已从部分地图归档恢复合并 PCD 成员并完成 CRC 校验；以下命令生成未对齐的地图与参考轨迹概览图：

```bash
cd /home/jian/p64_r3_q11_r5_ws && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/plot_map_reference_overview.py run/assets/leica/20220222_corridor/merged_scan.pcd run/assets/official_corridor_day.txt run/assets/paloc_corridor_day.txt docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/figures/map_reference_overview.png --stride 25
```

以下命令保留真实范围收据，欢迎在配额解除后恢复使用。恢复命令中的区间均为前闭后开。括号内工具包含标准的 7-Zip 归档目录和 CRC 校验。下列续传或实测解析步骤尚未通过。

```bash
cd /home/jian/p64_r3_q11_r5_ws && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/fetch_ranges.py map run/assets/map.metadata.sparse.7z 0:171515416 --workers 4
cd /home/jian/p64_r3_q11_r5_ws && 7z x run/assets/map.metadata.sparse.7z -orun/assets/leica 20220222_corridor/merged_scan.pcd
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/inspect_bag.py run/assets/corridor_lidar_imu.bag --frames 100
```

外置盘可直接提供 20220216_corridor_day.bag.7z 或 20220216_corridor_day.bag，以及匹配的 merged_scan.pcd。若提供原始录包，可在外置盘读取，同时在工作区保存前110扫描的传感器裁剪。限额退出属于刻意截断，用于首帧及100帧资格。保留原始绝对时标和消息字段。

完整目标归档到位后，可从压缩包流式生成前110帧小包，不在磁盘落下104 GB原包。`--drain-after-limit` 会在保留110帧后继续消费上游流至EOF，以便7-Zip完成成员CRC检查；此步骤读取完整解压流，耗时取决于磁盘与CPU。

下载监视器已在当前会话启动；它检查下载目录及`/media/jian`、`/mnt/usb_dataset_ntfs`、`/mnt/usb_ubuntu2004`、`/run/media/jian`中的目标归档。它识别官方13,118,034,723字节地图归档并在完整落盘后校验地图和`transformation.yaml`成员，也只接受大小及7z头部匹配官方32,244,197,311字节的完整录包归档。它忽略仓库内稀疏元数据，不移动或删除源文件；找到目标bag后仅在源卷剩余空间至少200 GB时，才把110扫描小包写回源卷并检查消息：

```bash
cd /home/jian/p64_r3_q11_r5_ws && python3 -u docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/watch_corridor_download.py
```

```bash
cd /home/jian/p64_r3_q11_r5_ws && python3 -u docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/watch_corridor_download.py
```

[官方录包](https://drive.google.com/file/d/1RI3nHok-IEvqRF2XHk8P6-3A1-YdPe0Z/view) · [官方地图目录](https://drive.google.com/file/d/1JHQahl4jgcTUADRGBMJPgNRbZn4m8CrO/view)
