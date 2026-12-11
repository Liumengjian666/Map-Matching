# 复现

使用独立实验工作区。本轮代码以 `51a74bbb2930806268e036d85e1000d09e6ffac8` 为输入生成试验入口。依赖原 M4 隔离构建的 NDT-OMP、VGICP、Ceres 和 M3 Shield1 作者库，尽管只有 BIEVR/原生 NDT 的指定分支运行，构建仍连接继承的库。原作者地图和参考在实验中只读。实验回放用同一自验证的全状态交接，8 线程配置；各臂顺序调用，TBB 可以在单臂内部并行。首尾窗口与探针的 CSV 各有明确作用域，避免覆盖实验用 `run` 之外的文件。

```bash
cd /home/jian/m3_frozen_map_ws && bash docs/m3_frozen_map_closure/build.sh
cd /home/jian/m3_frozen_map_ws && M3_FIXED_PROBES=1 bash docs/m3_frozen_map_closure/run.sh early 200
cd /home/jian/m3_frozen_map_ws && M3_FIXED_PROBES=1 M4_LATE_FORK=2524 bash docs/m3_frozen_map_closure/run.sh late 2624
cd /home/jian/m3_frozen_map_ws && bash docs/m3_frozen_map_closure/run.sh iilabs
cd /home/jian/m3_frozen_map_ws && bash docs/m3_frozen_map_closure/bench_cache.sh
cd /home/jian/m3_frozen_map_ws && python3 docs/m3_frozen_map_closure/evaluate.py
cd /home/jian/m3_frozen_map_ws && python3 docs/m3_frozen_map_closure/repeat_direction.py
```

Shield1 只读用 `shield1_mechanism_ws/run/shield1_cached.bag`、固定高度图、质心和 M4 handoff。覆盖评估沿用 60 ms 参考表及去程拟合变换。早窗各臂从原状态递推。尾窗先运行 F 至 252.4 s 前，再克隆完整均值、协方差、IMU 时钟与历史，严格检查分叉状态相同。参考对齐从不进入跟踪器。IILABS 使用 `m4_surface_ws/run/normal/diff_points.bin` 和 T11 OMNI 三个测试窗，DIFF 生成回波的方式可见 M4 的 `project_diff.py`。IILABS 共 6 个固定帧，种子来自统一的原生 NDT 分支。Shield1 原始场景与测试数据不随 Git 上传，完整两个短窗的测试轨迹、几何及统计数据已归档。

`range_valid_raw_returns` 是协议范围过滤后、去畸变和 0.1 m 取点前的真实回波数。连续表的 `effective` 是作者最后一次带雅可比的对应点数，终点重新算出的合法像素支持见固定帧表。预算校准仅首扫描统计，体素正式运行每帧一次。等预算随机使用同帧 F 点数，预算产生的 ID 查询不计入随机自身选点。按本协议部署直接复用该预算时，应计入该成本。完整运行不对算法后验对齐，不做运行中参数搜索。

工程首次回放缺失范围合法原始回波计数与 ID 查询的独立诊断计时，补记后沿冻结参数复跑，以第二次作为归档计时。工程首次尾窗前缀重复打印了同样的三个早窗探针，归档版本过滤该前缀重复。两次都没有增加独立探针位置。ROS1 历史成熟 F 实时结果来自 M4 handoff，本轮只是短窗离线机制对照。
