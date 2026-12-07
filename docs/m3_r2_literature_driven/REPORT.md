# M3-R2 成熟高度图复现与固定先验诊断

**作者源码已运行，固定先验只读适配通过。微小结构独立辨别收益未通过。自主改进和 M4 暂停，等待科研总控验收。**

## 原版与数据条件

- BIEVR-LIO 作者版本 ccb78282786c3e191e7bb8a8069f751b42ef759e 在 ENWIDE TunnelD 原始录包上输出 1,186 条轨迹与实际 MID 细密采样。20.004–33.007 s 位移 23.902 m，MS60 为 25.112 m。全序列刚体对齐位置 RMSE **55.41 m**，未复现论文表 III 的 **4.35 m**。已保留实际轨迹和差异。GEODE Shield1 的本地链接缺失挂载，官方录包下载返回配额，正控 **BLOCKED**。 [原版结果](ORIGINAL_METHOD_REPRODUCTION_RESULTS.csv) · [数据资格](DATASET_QUALIFICATION.md)
- BIEVR、DeCOD、FE-LOAM 原文与有关实现已核对。DR-ICP 仅取得版本记录、公开摘要和引文，全文及复现 **BLOCKED**。 [公式与源码](PAPER_TO_CODE_MAPPING.md)

## 固定先验实测

- 使用作者体素平面、距离加权 5 cm 高度图、掩码、高斯平滑、MID 和梯度。固定图由 TunnelS 独立回波构建。保留相同候选、点数与强方向信息对照。12 帧包含 ENWIDE、FusionPortable、IILABS 及历史 H 样本。0.10 m 像素作为分辨率控制。 [地图构建](FROZEN_MAP_BUILD.csv) · [共预算](MICRO_GEOMETRY_COMPARISON.csv)
- 第 244 帧全点 17,987 中 17,691 个查询点具有非零 MID。画面局部的跨时间组共同预测差中位数 **44.6 mm**，接近像素尺度。MID 与实际弱方向变化的 Spearman 相关为 **0.094**。图像切向项使该帧弱向曲率代理由 380.54 增至 443.38，未提供可信跨模式纠错证据。 [实测点云及弱方向图](FIXED_MID_STRUCTURE_AND_WEAK_DIRECTION.png) · [失败机制](FAILURE_MECHANISM.md)
- ENWIDE 六帧中四帧覆盖条件参考。三个原生误排中，等预算 MID 选点配 NDT 纠正 **0/3**，完整共同支持高度图评分也纠正 **0/3**。原本首位的第 199 帧，在 5 cm 同预算 MID 的 NDT 对照下降至第 5。分辨率缩小可改善或恶化排序。跨走航 ENWIDE 共框和 FusionPortable 分站重复性仍未闭合。 [多候选](MULTI_CANDIDATE_RESULTS.csv)

## ROS1

ENWIDE 原速回放处理 329 帧。相对于冻结 M0+M2 的同一录包，时间戳、全点 NDT 输入、地图更新次数与全部位姿项一致。仅结构诊断中位数/P95 **5.53/14.83 ms**，整体输出 **3.47 Hz**，队列峰值 **240 帧**。独立地图构建启动约 7.02 s。已实际发布并核对 RViz 三类结构与轨迹。 [时延实测](RUNTIME_RESULTS.csv) · [回放入口](ROS1_REPLAY.md)

| Gate | 状态 | 依据 |
| --- | --- | --- |
| A | PASS | 原文和代码可追溯，DR-ICP 全文子项 BLOCKED。 |
| B | FAIL | ENWIDE 原版运行完成，论文误差量级未复现；GEODE 正控 BLOCKED。 |
| C | PASS | 作者高度图和 MID 与独立冻结建图回波接口实际贯通。 |
| D | FAIL | ENWIDE 找到有起伏的表面，稳定且可区分的微小结构收益未建立；GEODE 正例 BLOCKED。 |
| E | BLOCKED | 仅登记有反例支撑的方向性假设，不进入自主方案实现。 |
| F | FAIL | 同预算和同合法支撑均未改善误排 Top-1；跨分辨率收益不一致。 |
| G | PASS | 只读 C++ 实际接入 329 帧回放，正式位姿不受影响；10 Hz 部署 FAIL。 |
