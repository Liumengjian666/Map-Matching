# 实际源码调用链

|阶段|文件、函数及关键变量|
|---|---|
|作者消息入口| `author_bag.cpp:18–33`，作者 `msgToPointcloud`、`msgToImuMeasurement` → `Synchronizer::synchronizeData` → `Pipeline::processFrame`。|
|冻结图和历史| `author_replay.hpp:12–37`、`frozen_map.hpp:11–47` 只读载入 `outbound` 当帧姿态和已有观测体素，包括原始地图像素及实际质心。|
|作者状态导出| `author_handoff.patch` 应用后 `pipeline.cpp:120–140` 根据时间使用去程姿态并启动冻结图匹配。第 167 行 `LsqRegistration::computeTransformation`，第 178–185 行惯性滑窗，第 187–208 行按截止时间导出 `posterior` 和 IMU。|
|共同状态| `localizer.cpp:587–637` 导入 `handoff.txt`、`author_motion.csv` 和 (Q)。`tracker_import.cpp:6–16` 写入 `mean` 和原生时间戳。分支在 `localizer.cpp:684–699` 通过 `r2_fork` 复制并断言均值与协方差完全相同。|
|因果传播和去畸变| `localizer.cpp:640–665,701–727` 收发队列、扫描尾实际相邻 IMU 插值和门控。 `Branch::predict/deskew` 第 451–475 行；`Engine::update` 第 736–755 行构建各臂自己的因果预测和扫描。|
|成熟配准| `Matcher::computeTransformation` 第 307–391 行。A 直接进入 1 m DIRECT7，B 先进行 2 m 再进入 1 m，F 为作者 MID 采样 + 高度残差和切向雅可比。共用 15 cm 目标点资产与冻结高度图。|
|提交及日志| `Engine::update` 第 756–785 行，单次 `tracker.correct`，接收一次融合结果。 `View::publish` 第 524–562 行发布地图访问坐标的预测、匹配、后验、观测提交和 M2 只读诊断。|

A 与 B 仍按上一轮冻结原生流程决定提交。A 的成功提交次数只反映流程执行。B 的收敛标志也不能判定真实匹配有效。单独报告抽样的 DIRECT7 有支撑点数、F 有效高度残差点数及严格参考误差。
