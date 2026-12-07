# 实际源码数据流

```mermaid
flowchart LR
  A[冻结点云预处理] --> B[原生 IMU 与 UKF 预测]
  B --> C[原生 DIRECT7 点信息]
  C --> D[完整矩 支撑 分半重复性]
  D --> E[条件谱与弱子空间]
  B --> F[冻结原生 NDT]
  F --> G[冻结 UKF 和轨迹]
  F -.独立诊断.-> H[POST]
  E --> I[ROS1 和诊断日志]
```

构建从冻结 R2 底稿生成独立执行器。`build.py` 将只读观察器接在原 `tracker.correct(stamp,actual_scan)` 前后。对于 M1/R2，`Matcher::moments` 通过只读回调把已算数据复制到 M2，等选点完成后从这份数据累加 PRE 和 SUBSET，地图无需重查。M0 独立路径从完整预处理云查询同一原生网格。POST 使用实际已配准姿态，是额外诊断。

[主矩阵计算](m2.hpp) · [时间位置与复用](m2_pipeline.hpp) · [精确模型和对照](m2_fixed.hpp) · [真实调用锚](build.py) · [冻结 UKF](../m1_r1_information_preserving_ndt/SOURCE_CODE_FLOW.md)

本轮生成的 `run/build/causal.cpp` 第 225 行读取诊断开关，第 911 行启动本帧统计复用，第 920～921 行结束回调并计算预位姿结果，第 939～941 行依次调用已确定输入的原生配准及后验诊断。实际 `PoseEstimator::correct` 在从 R2 底稿继承的 `tracker.cpp` 中接收点云并执行原生 NDT、观测构造和 UKF 更新。
