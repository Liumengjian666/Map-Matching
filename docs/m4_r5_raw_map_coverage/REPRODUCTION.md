# 复现实验与资产核验

本轮是冻结地图的点级覆盖审计，无新算法、无下载、无重新建图。完整逐点回波索引临时用约1.8 GB memmap；结果CSV、输入哈希和原始扫描支持均已归档。重算时先核实冻结资产哈希，再按下面单行命令执行。

## 先验条件

- Ubuntu/ROS Noetic，Python 3、NumPy、Pandas、SciPy、Matplotlib。
- 原始捕获、15 cm代表地图、M4-R4冻结源点/状态，路径及SHA列在 `MAP_CAPTURE_AND_VIEW_CONTRACT.md`。
- 原始F-ID只读原因探针依赖已完成的M4-R4工作区、作者BIEVR/Ceres/ROS/PCL/NDT-OMP环境与本地Shield1 bag。脚本不修改稳定机器狗工作区。

## 重建同状态拒绝阶段（仅诊断日志）

```bash
docs/m4_r5_raw_map_coverage/build_reason_probe.sh
```

```bash
docs/m4_r5_raw_map_coverage/run_reason_probe.sh
```

运行输入固定为Shield1原录包、旧冻结15 cm代表图、旧观察高度图、旧centroid索引、M4-R1完整状态边界及F-ID分支；frame上限2624。编译/输出位置位于本独立研究工作区 `run/`。此探针只增加每源点拒绝阶段CSV，不改配准、匹配点、UKF或观测决定。重放后必须比较 `F.csv` 与历史M4-R4 `F.csv` 的冻结轨迹/哈希列，并验证31,925个point ID与既有四类标签完全相同；失败时不要继续统计。

## 精确原始回波覆盖

```bash
python3 research/m4_r5_raw_map_coverage/audit_raw_coverage.py
```

该脚本顺序读取2,400个阶段0捕获，检查帧数/回波总数/时间序与完整性，生成float64世界坐标和扫描ID/测距memmap；在全部56,862,207个合法建图回波上构造SciPy KD树，对冻结六帧源点按原0.10 m、0.30 m门槛做精确近邻、distinct-scan支持和原代表点比较。不会读返程扫描、测试GT或全程后验轨迹。

```bash
python3 research/m4_r5_raw_map_coverage/augment_scan_support.py
```

给每个半径0.30 m内查询点追加最近两条不同建图扫描的扫描号、时间、点距、建图实测测距、世界系视向以及视角夹角/传感器原点基线。

```bash
python3 research/m4_r5_raw_map_coverage/summarize_and_plot.py
```

生成层级汇总、逐拒绝阶段归因、三张覆盖图，并断言：31,925个point ID和四类资格与M4-R4一致，原因探针重放与历史F-ID位置/观测决策/选点哈希一致。输出表和图写入本目录。

## 已归档的精简回执

`RAW_MAP_COVERAGE_RECEIPT.json`保存捕获、PCD、源点池哈希、样本数量和精确KD树信息；`analysis_receipt.json`记录同状态一致性检查及输出图。`RAW_MAP_COVERAGE.csv`是最终逐点主表，附最近回波和两条不同扫描支持细节。条件参考位置反事实只记录在 `REFERENCE_POSITION_COUNTERFACTUAL.csv`，不能用于在线运行。

2,624帧原因重放原始轨迹、共同初始状态和输入接收回执分别保存在 `CAUSE_REPLAY_TRACE.csv`、`CAUSE_REPLAY_INITIAL_STATE.txt`、`CAUSE_REPLAY_RECEIPT.csv`。逐点拒绝原因在 `RAW_MAP_COVERAGE.csv` 中，不需保留临时 `run/` 索引文件。

全量Python输出可在重算后与已归档数据对照；所有linux命令均为一行。该验证不是定位算法精度实验，不要从近邻覆盖统计推导位置真值或U的优化性能。
