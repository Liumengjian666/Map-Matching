# M5 K 接口

- Shield1 回放在 `main` 中以试验臂 `K` 启用，供 `Matcher::solveFrontend` 选择 H 原有的 NDT 或 F。IILABS 的 `K` 和 `L` 分别是 M1 关闭和开启。K/L 的其他选择条件与 H/J 相同。
- `Matcher::fineInformation` 聚合 F 匹配终点实际有效点的加权残差 Jacobian。仅对 H 已接收的 F 匹配复查作者高度图，每个有效点对应一项信息。 `Native::screen(..., active)` 全点路径复用 H 在 NDT 匹配终点已有的只读 DIRECT7 遍历。M1 路径对实际保留的子集另做一次终点信息查询。 `Matcher::nativeSpace` 转到共同观测坐标。
- `motion::describe` 返回支撑点数、六个特征值、两组信息差、共同支持方向的列基以及秩。 `mapDecision` 在原 tracker 地图校正决策钩子内消费这些结果。满秩交回原生更新，秩 1–5 调 `PoseEstimator::correctProjectedMap` 完成一次降维更新，零秩或 H 没有合格地图观测时本扫描只保留惯性预测。无效后验回滚并保留拒收原因。
- `hypotheticalFullMap` 在八个预定扫描处对内存中的 UKF 副本做反事实完整更新。此对照共享 K 当时的预测状态和候选，不影响真实传播或地图。
- 每扫描输出 H 的尝试、接收和拒收原因、K 的真实更新分支、排序特征值、支撑、预测与后验、可用匹配位姿、速度和零偏。投影帧另有保留与去除的局部创新模长及状态修正量。 `REJECT_ZERO_RANK`（前端候选有效而支撑子空间无方向）和 `NO_H_OBSERVATION`（前端无合格候选）在统计中保留为不同事件。
- 编译链接冻结 tracker 对象，只加入两个非虚方法；没有增加 state 字段。地图、IMU 模型和因果交接文件使用冻结资产。方法入口限当前共同 UKF，无独立里程计 UKF 的路径。

源码见 [前端与观测钩子](../m4_state_handoff/localizer.cpp)、[IILABS 入口](../m4_surface_ndt/normal_runner.hpp)、[子空间](subspace.hpp) 和 [UKF 接口](tracker_projection.cpp)。H 原有 ROS 标记代码可显示 K 的决策文本，实际 ROS 原速验收取决于短窗准入。
