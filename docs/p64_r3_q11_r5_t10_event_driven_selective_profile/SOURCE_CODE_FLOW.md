# T10 实现路径

build.sh 在隔离目录构造被验收的 T8/T9 研究程序并执行 T10 overlay.py。t10.hpp 实现量纲归一、Schur 诊断与状态机，decision.inc 实现候选模式选择性重优化。T9 冻结机制作为可运行对照继承，T10 联合配置启用 B2、C2 和 E0。

1. 传感器按时序进入 causal.cpp 帧循环。PoseEstimator::predict 传播所有不晚于扫描的 IMU；PoseEstimator::correct 调用原生 NDT。原生 computeTransformation 复制当下 Hessian 和状态，computeDerivatives 从已有单点得分快速计数。启用 light 日志时省去固定目标与 oracle 的研究诊断，A、D0、E0 和 T10 都使用同样设置。
2. 决策回调把实际原生 NDT 评分、合法奖励支撑、收敛及地图坐标创新量交给 Risk::observe。t5::decide_once 分别执行 B0/B1/B2，C0/C1/C2 决定继续、只保持或搜索。有效 B2 预筛在正常路径不访问细图。
3. 恢复沿冻结有限弱轴搜索，E0 重用零槽强解后用 DIRECT7 标量评分。E4/E5 复算至多两个分离模式。t4::modes 重检候选邻域资格，peaks 保留既有半步搜索。C2 主动探测先确认真实的候选竞争。
4. t4::refine 仍执行原点面精修，随后全源强向条件最优及 20 mm、0.2° 和 0.002 代价守卫。失败回退为原生地图观测。每帧最后只进入一次 UKF 校正。
5. ROS1 bridge 收受真实消息，发布 map、扫描、TF、轨迹、候选、弱轴、风险和恢复状态。C++ 记录输入 IMU 预测间隔；ROS 桥记录输入到结果时间和未输出消息数。遥测文件不参与定位决策。
