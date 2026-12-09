# M8-R2 全程基线与数据闭环

本轮按 V2.4 优先运行完整测次。冻结定位器和采样方法，修改限于离线运行器的帧数保护、资产流水线与评价接口。Boreas 沿用冬图春测。FusionPortable 使用已有 Corridor。Newer College 维持官方 Short。IILABS 是历史完整条件性对照。

## 实验状态

Boreas 官方对象清单包含961个冬季建图包和8,866个春季定位包，合计49,626,054,576 B。冬季961帧已经生成并冻结8,277,226点的全路线地图。春季顺序缓存和原生NDT整段回放已经开始。首轮高并发传输出现5个超时或短读对象；同清单续传后，完整 GET 再出现系统性 `IncompleteRead`，日志在切换时记录54个失败对象，常见截断位置约1.2 MB。失败对象的 HEAD/ETag 与官方清单一致；一份失败包通过1,000,000 B HTTP Range 分段恢复，最终长度及 MD5 均匹配。已停止整包 GET 下载器，启动可断点续传的范围恢复任务；原生NDT进程仍保持原有因果状态并等待有序输入，未跳帧或重置。当前范围恢复尚在运行，任何前缀都不计作完整定位结果。 [范围恢复实现](fetch_ranges.py) · [运行器核验](RUNNER_COMPATIBILITY.json) · [执行状态](results.json)

Corridor 使用完整32.24 GB的官方原包。已在首帧验证时间关联、内置 IMU 比力及官方 LiDAR 参考对 Leica 图的物理支撑。该条件协议允许解释冻结图定位与公开参考的贴合程度，仍不能提供独立绝对真值。原生 NDT 与冻结 PCL GICP 均完成 5,726 扫描，且共用 4,404 条严格 5 ms 参考配对（76.91%）。NDT 位置 ATE RMSE 为 0.05236 m、P95 0.08081 m、最大 0.29308 m；1 秒平移 RPE 为 0.03716 m，关联区间无持续 1 秒的 0.50 m 严重失锁。核心中位数 45.03 ms、端到端 P95 124.39 ms、整段进程吞吐 16.34 Hz。GICP 在约 116.6 s 首次超过 10 m 参考误差，约 120.8 s 起不再接受地图观测，随后只靠 IMU 传播而发散；全段 1,208/5,726 扫描获得地图更新，ATE RMSE 440,568 m，严重误差累计持续约101.79 s。这个结果属于本次固定 GICP 参数和滤波协议，不代表 GICP 在其他参数或环境中的一般性能。完整轨迹和错误曲线未裁剪。没有参考的扫描仍保留在运行输出中。 [坐标合同](MAP_GT_INIT_CONTRACT.md) · [覆盖](COVERAGE_REPORT.md) · [GICP 失败分析](GICP_FAILURE_ANALYSIS.md)

Newer College 缺少五个完整扫描分卷及7,300帧。本轮静止 IMU 对机器人 Base 解释给出0.862°竖直误差，对直接光学解释为91.560°，支持机器人 Base 的条件口径。完整走航仍受分卷与实际发布轴导出记录阻塞。当前结果不足以评价跨数据集共同退化，也不足以确认 M1 在大规模输入上的独立采样优势。 [缺帧名单](NCD_MISSING_SCAN_TIMESTAMPS.txt) · [静止实证](NCD_STATIC_AXES.json)

## Shield1 勘误

| 历史分支 | 1 m 轴向相对 RMSE | 正确的 10 m 轴向相对 RMSE |
|---|---:|---:|
| A 原生 NDT | 1.335 m | 10.905 m |
| B 串行多分辨率 NDT | 1.207 m | 9.857 m |
| F | 0.470 m | 0.827 m |
| J | — | 0.957 m |

此前 R1 报告仅误抄 A/B 列。原提交及 M7 原始值保持可追溯。纵向定位 FAIL、三维误差改善与10 Hz数据链 PASS 分别保留。 [M7 原表](../m7_lean/CONTINUOUS_LOCALIZATION_RESULTS.csv)

## 当前可支持的比较结论

本轮新增一个完整公开走航对照（FusionPortable Corridor）和一条正在运行的完整 Boreas 对照。FusionPortable 的 NDT 条件性轨迹平稳，而该冻结 GICP 设置在约两分钟后丢失可接受地图更新；不能据此外推到 GICP 的最佳实现。IILABS 是此前已接触的条件性参考数据，不是新增盲测。Newer College 缺失分卷覆盖整段，不能拼成完整因果走航。因此当前尚未完成三个新的合格完整数据集，也不能宣布跨场景泛化通过。

GICP 的 440 km 级最终误差主要是**运行器所见的失败结果**：前1,208帧有地图更新；第1,208帧（120.799 s）起 `updates=0`，后续状态完全由该冻结滤波器的 IMU 前向传播继续形成。它不应被解释为 GICP 的独立 ATE 精度表现，也不应从轨迹中删除；报告同时给出首次持续误差、停止地图更新和未截断全程结果，以揭示失效后的状态发散。NDT 和 GICP 使用同一地图、传感器序列、初始化、滤波器及 CPU 计时设置，但登记的 PCL GICP 最大对应距离为1 m、最多25次迭代、变换阈值0.001，结论只限于这一冻结参数化。

当前 Gate 汇总：FusionPortable 完整双基线 PASS（条件性地图相关评价）；Boreas 完整基线 IN_PROGRESS；Newer College BLOCKED；三个主数据集的闭环仍 BLOCKED。全段采样消融尚未执行：当前因果门槛按冻结协议规定，只有原生 NDT 全参考覆盖且无严重失锁时才继续。IILABS 的历史 M1 结果保留为条件性采样证据，不能替代 Boreas 大规模场景验证。

## 文件索引

- [各数据集及资格](DATASET_MANIFEST.csv)
- [完整基线数值](FULL_BASELINE_RESULTS.csv)
- [对照与采样结果](COMPARATIVE_RESULTS.csv)
- [运行时指标](RUNTIME_RESULTS.csv)
- [单行复现入口](REPRODUCTION.md)
