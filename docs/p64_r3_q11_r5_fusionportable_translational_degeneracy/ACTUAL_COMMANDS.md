# 已执行与条件复现命令

已执行双参考比较及 Python 编译检查。

```bash
cd /home/jian/p64_r3_q11_r5_ws && OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/compare_references.py run/assets/official_corridor_day.txt run/assets/paloc_corridor_day.txt docs/p64_r3_q11_r5_fusionportable_translational_degeneracy
cd /home/jian/p64_r3_q11_r5_ws && python3 -m py_compile docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/*.py
```

以下命令保留真实范围收据，欢迎在配额解除后恢复使用。恢复命令中的区间均为前闭后开。括号内工具包含标准的 7-Zip 归档目录和 CRC 校验。下列续传或实测解析步骤尚未通过。

```bash
cd /home/jian/p64_r3_q11_r5_ws && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/fetch_ranges.py map run/assets/map.metadata.sparse.7z 0:171515416 --workers 4
cd /home/jian/p64_r3_q11_r5_ws && 7z x run/assets/map.metadata.sparse.7z -orun/assets/leica 20220222_corridor/merged_scan.pcd
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/inspect_bag.py run/assets/corridor_lidar_imu.bag --frames 100
```

外置盘可直接提供 20220216_corridor_day.bag.7z 或 20220216_corridor_day.bag，以及匹配的 merged_scan.pcd。若提供原始录包，可在外置盘读取，同时在工作区保存前110扫描的传感器裁剪。限额退出属于刻意截断，用于首帧及100帧资格。保留原始绝对时标和消息字段。

```bash
cd /home/jian/p64_r3_q11_r5_ws && source /opt/ros/noetic/setup.bash && python3 docs/p64_r3_q11_r5_fusionportable_translational_degeneracy/filter_raw_rosbag.py run/assets/corridor_lidar_imu.bag --limit 110 < run/assets/20220216_corridor_day.bag
cd /home/jian/p64_r3_q11_r5_ws && sha256sum run/assets/20220216_corridor_day.bag run/assets/leica/20220222_corridor/merged_scan.pcd
```

[官方录包](https://drive.google.com/file/d/1RI3nHok-IEvqRF2XHk8P6-3A1-YdPe0Z/view) · [官方地图目录](https://drive.google.com/file/d/1JHQahl4jgcTUADRGBMJPgNRbZn4m8CrO/view)
