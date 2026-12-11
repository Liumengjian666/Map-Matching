# 真实实验复现

依赖已构建的 M3 上轮运行库和 M4 隔离工作区，继承原作者 BIEVR、Ceres、NDT-OMP、IMU 初值与冻结图。所有运行串行，每个局部匹配可使用原 8 线程设置。实验重新从历史只读回放中得到预登记探针的真实去畸变点池及匹配前种子。历史 F/原生预测路径负责状态来源，CDMA 只返回影子结果。Boreas 本轮未再构建完整细图。

```bash
cd /home/jian/m3_cdma_ws && bash docs/m3_r4_cdma/build.sh
cd /home/jian/m3_cdma_ws && bash docs/m3_r4_cdma/run.sh build_shield
cd /home/jian/m3_cdma_ws && bash docs/m3_r4_cdma/run.sh build_iilabs
cd /home/jian/m3_cdma_ws && bash docs/m3_r4_cdma/run.sh shield
cd /home/jian/m3_cdma_ws && bash docs/m3_r4_cdma/run.sh iilabs
cd /home/jian/m3_cdma_ws && bash docs/m3_r4_cdma/measure_memory.sh
cd /home/jian/m3_cdma_ws && python3 docs/m3_r4_cdma/evaluate.py
```

`build_shield` 的实际输入是 `shield1_mechanism_ws/run/prefix/capture.bin`。构图守卫拒绝包含返程记录的 `frozen_seed/capture.bin`，该尝试没有生成属性表。改用有既有 SHA 证据的独立去程输入后仍保留守卫。IILABS 回波是上轮 `m4_surface_ws/run/normal/diff_points.bin`。两套图表先固定再积累两组独立高度。每次复现的原始表、资源报告与误差文件写到独立工作区的 `run/`。脚本会重新生成同名结果，请保留已归档数据。数值校验的固定门槛与预算门槛见分组合同及定义文件。
