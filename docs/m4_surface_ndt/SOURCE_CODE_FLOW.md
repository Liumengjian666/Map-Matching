# 实际数据流

|路径|源码位置|
|---|---|
|冻结粗叶复用|父目录 `m4_state_handoff/localizer.cpp:195` 的 `Native::surfaceObjective` 提供自身粗体素、高斯核和实际细图引用。|
|成熟对照及 G 接入|该文件第 327–395 行的 `Matcher::computeTransformation`。A/B/F 保留冻结算法，D/F/G 用同一 `sampleInformed`，V 使用官方 CPU `FastVGICP::align`。G 返回实际匹配位姿供 UKF。|
|细曲面与目标| `surface.hpp` 的 `height` 和 `Kernel::reward`；`surface.cpp:20` 的 `Objective::evaluate` 对粗叶与作者像素图累加。|
|优化及回退| `surface.cpp:108,128` 的 `fixedTrial` 和 `optimize`，`localizer.cpp:357–380` 在无初始替换时调用同点集原生路径。|
|真实滤波| `localizer.cpp:759,885,915` 共状态分叉、窗口入口及唯一 `tracker->correct`。|
|同状态诊断| `localizer.cpp:769–838` 从实际 F 预测和点云记录配准终值、试探、支持以及九点剖面。|
|正常回归| `normal_runner.hpp` 的 `prepare` 从 DIFF 独立扫描生成一次细层图，`window` 用预存 OMNI 扫描和实际 IMU 依次更新 A/G。|

在线回放在每个扫描仅允许一次地图观测。同一预处理共用两份冻结地图。影子诊断不改变 F 状态，晚窗从实际 F 滤波后验复制。Shield1 参考轨迹只进入评估。IILABS 回归继承旧三区段各自的首帧动捕种子，首帧之后不输入测试参考。这组只作为条件性正常回归，不计为从无测试参考起点取得的正式准入证据。
