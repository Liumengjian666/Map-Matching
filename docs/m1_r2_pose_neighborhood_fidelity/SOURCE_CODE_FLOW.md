# 源码调用链

```mermaid
flowchart LR
    A[冻结预处理] --> B[原生 UKF 预测]
    B --> C[当前预测处 R1 点贡献]
    C --> D[一次 DIRECT7 探测]
    D --> E[同一空间分层选择]
    E --> F{保真采样检查}
    F -->|50 或 80%| G[选点输入]
    F -->|100%| H[完整输入]
    G --> I[原生 NDT 一次]
    H --> I
    I --> J[原生 UKF 一次]
```

`build_r2.py` 从已验收的 R1 编译底稿生成独立目录。编译不写入机器狗工程或 R1。离线分叉通过 `PoseEstimator::r2_fork` 使用复制构造得到全部 UKF 状态、协方差和内部缓存，并保留原有时间成员。每个分支执行实际 `correct`，随后接收主线程实际读到的同一下一帧 IMU。独立正式 M0 轨迹继续运行。

`r2_selection.hpp` 的 `Matcher::probe` 访问相同地图的现有 DIRECT7 高斯叶。`r2::select` 构造两个额外维度，进行预算选择及标识。其结果由 `r2_overlay.py` 写入 R1 已存在的 `actual_scan`，调用 `tracker.correct(stamp, actual_scan)`，后者设置原生 PCL NDT 源云，沿用变换求解及 UKF。每帧相同时间标签的预算和状态由 `ros1/live_r2.py` 发布。诊断轴计算、真实参考及已归档帧号均只在机制实验路径使用。

[真实 C++ 分叉](r2_common.hpp) · [冻结源码补丁](build_r2.py) · [输入路径](r2_overlay.py) · [选择器及开销](r2_selection.hpp)
