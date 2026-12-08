# 调用链

```mermaid
flowchart LR
  R[原始 Livox 与 IMU] --> S[扫描尾同步]
  S --> W[冻结高度图跨转弯暖启动]
  W --> C[复制相同 UKF 状态]
  C --> P[每臂 IMU 传播与去畸变]
  P --> F[A 到 F 成熟配准前端]
  F --> U[一次共同 UKF 地图观测]
  U --> T[状态轨迹与 ROS1]
  T --> G[离线共同参考评估]
```

- 局部源码 localizer.cpp 的 convert、Engine::add、Engine::drain 解析原始 Livox 链路并处理队列。
- Engine::fork 和 Branch::predict/deskew 对接历史 PoseEstimator::r2_fork/predict。分叉前的检查比较完整均值和 P。
- Matcher::computeTransformation 使用实际原生 PCL NDT-OMP 或作者 LsqRegistration::computeTransformation。原版作者 sampleInformed 用于 D/F，E 和 F 只有采样前端不同。
- Engine::update 调用同一个 PoseEstimator::correct，记录 map_updates 增量及时间。各算法输出以其自身 UKF 更新回到下一帧。
- View::publish 发布地图、扫描、粗细样本、匹配位姿、轨迹、弱方向和 I/O 统计。evaluate.py 接受固定去程变换及共同参考索引，测试轨迹只读。
