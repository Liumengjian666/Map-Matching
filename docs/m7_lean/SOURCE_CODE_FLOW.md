# 真实调用链

|源码|实际执行|
|---|---|
|[localizer.cpp](../m4_state_handoff/localizer.cpp) 的 Engine 构造及 add|读取冻结 NDT/高度图，构建原索引，接入完整因果状态；接收 Livox 和 IMU，时序排序并等待合法的尾部 IMU|
|[Engine::update:1323](../m4_state_handoff/localizer.cpp#L1323)|旧模型 IMU 预测、去畸变、10 cm 降采样，把预处理扫描送入原 tracker|
|[Matcher::runFrontend:721](../m4_state_handoff/localizer.cpp#L721) 与 [Native::screen:212](../m4_state_handoff/localizer.cpp#L212)|实际完整扫描 DIRECT7 统计，M2 决定分支。初次查询给 M1 提供统计，这项复用来自冻结 H|
|m1::select 或作者 sampleInformed|前者以真实子集喂给 native.align；后者给作者 LsqRegistration。两边均保留结束位姿真实支撑计算|
|[mapAdmission:839](../m4_state_handoff/localizer.cpp#L839) 及 tracker.correct|J 只走原生校正；无可靠观测保持实际惯性预测。每扫描检查更新计数|
|[View::publish:993](../m4_state_handoff/localizer.cpp#L993)|固定图、扫描、参加匹配的粗细点、IMU预测、匹配位姿、后验路径和分支/观测状态。话题有订阅者时构建扫描可视化消息|
|[NDT 优化构建](build_fast.py)|单个源点在单次试探位姿的雅可比和二阶导数与 DIRECT7 高斯叶无关。仅从叶循环提到点循环，空邻域不计算。原叶分配、合法性、协方差、归一权重、梯度/Hessian 加和、步长和终检保持。动态链接记录验证代码进入实际库调用。|

耗时中 h_screen_ms 含 DIRECT7 查询、点矩阵和初始 M2 判别；m2_initial_ms 单记 M2 判别。h_validate_ms 含真实末端重查、谱或像素检查和观测创新。match_ms 含求解器内部动态叶/表面关联；没有把屏幕或性能日志时间切进内核求解。core_ms 不含回调前已完成的扫描解码及可视化，callback_wall_ms 包含扫描解码及实际发布；它仍不包括外部网络或磁盘同步时间。UKF 包装时间部分与前端验证相重合，不能相加。
