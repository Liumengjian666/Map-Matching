# 运行调用链

```mermaid
flowchart LR
    A[真实 LiDAR 及 IMU] --> B[冻结预处理和 IMU 前向传播]
    B --> C{M1 开关}
    C -->|关闭| G[全量预处理云]
    C -->|启用| D[现有地图 DIRECT7 读查询]
    D --> E[奖励 梯度 PSD 信息和分层采样]
    E -->|局部保持达标| F[保留云与删除索引]
    E -->|回退| G
    F --> H[原生 NDT 优化]
    G --> H
    H --> I[原有 UKF 更新]
    I --> J[实时轨迹]
    F --> K[ROS1 保留云 删除云及质量状态]
```

| 数据及函数 | 源码位置和关键变量 |
|---|---|
| 原生回放与 IMU | 冻结 T13 构建目录 `causal.cpp` 第 262–297 行，`tracker.predict(t,acc,gyro)` 逐条传播至扫描时标，`scan=downsample(raw)` 完成共同预处理。 |
| 集成与实际 NDT 输入 | [生成源码的适配](integrate.py) 中替换 `tracker.correct(stamp,scan)` 的单个调用点。`run/m1-build/causal.cpp` 第 873、890–892 行分别选择输入、调用配准与记录统计。`actual_scan` 是被交给 PoseEstimator 的真实 PCL 点云，`selection.csv` 在同一调用后记录实际点数和观测次数。 |
| 原生地图查询 | [选择器](selection.hpp) 第 28–61 行的 `Matcher::moments` 读取 `target_cells_.getNeighborhoodAtPoint7`、叶均值和逆协方差。地图类沿用历史 `scoring.hpp::Scorer`。 |
| 原生配准 | 冻结 `tracker.cpp` 第 140–190 行构造 IMU 初值后执行 `registration->setInputSource(cloud)` 与 `registration->align`。冻结 `pclomp/ndt_omp_impl.hpp` 第 243–279、509–550 行积累真实 NDT 近邻、奖励及导数。 |
| UKF | 冻结 `tracker.cpp` 第 192–228 行获取最终变换，构造位置及四元数观测并执行原有 `ukf->correct(observation)`。每扫描至多一次更新。 |
| ROS1 | [回放节点](ros1/live_m1.py) 从原生桥接获取消息和实时轨迹，显示同一时标的保留点和删除点。配准核心仍消费真实传感器数据。 |
