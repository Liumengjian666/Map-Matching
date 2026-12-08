# 作者状态到原生 UKF

作者版本 `ccb78282786c3e191e7bb8a8069f751b42ef759e`。从扫描尾输出 (T_{WI}) 和惯性滑窗的最新后验，不使用后验重优化后的历史轨迹。

|量|作者源码和单位|接收端|
|---|---|---|
|位置和姿态| `BIEVR/src/pipeline.cpp:93–104,149–157`；(T_{WI}) 将 IMU 点转换至地图 (W)，米。Eigen 数据存储为 xyzw。| (p_U=Qp_W, q_{UI}=q_Qq_{WI})。UKF 状态存储 qwxyz。|
|速度| `BIEVR/src/imu_integrator.cpp:253–259`；(Q_i\Delta v) 和 (G\Delta t) 都在世界系，故 (v) 为地图世界系 m/s。| (v_U=Qv_W)。|
|零偏| `pipeline.cpp:96–100,286–335`；`acc_bias_`、`gyro_bias_` 在 IMU 体坐标，输入分别为 m/s²、rad/s。滑窗联合优化共享偏置及各状态速度。| SI 数值原样导入 UKF 第 10–15 项（零索引）。|
|重力| `gravity_dir_ * kGMagnitude`；值从预测式中减去。| 用 (Q) 将补偿向量旋至世界 +Z，物理重力为 −Z。|
|加速度尺度| `initializeBias` 解出 `imu_acc_scale_`，预测前对原始加速度乘尺度。| 本序列实测 1。输入缩放一次，偏置已是 SI。|
|时标和历史| `Synchronizer::synchronizeData` 线性插值 IMU 到扫描尾。已发布后验时间等于最近一次同步 IMU 时间。| 将 `prev_stamp` 等设为交接时刻，导入此前约 0.30 s 的作者预测和各扫描尾后验。|
|协方差|作者维护预积分协方差及滑窗因子。没有公开与本 UKF 状态同构的 16×16 后验。|所有臂采用原生构造先验 (0.01I_{16})，保留实际入参矩阵。|

作者滑窗固定扫描配准得到的位置及姿态，并按惯性约束优化速度、零偏、重力方向，窗口最老速度固定。仅导入作者后验状态和最近历史，不把预积分因子的 9 维协方差重解释为 UKF 的 16 维协方差。W1 仍在作者后端独立运行。

[作者 pipeline.cpp](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/src/pipeline.cpp) · [作者 imu_integrator.cpp](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/src/imu_integrator.cpp) · [论文 §III-C](https://arxiv.org/html/2604.14421v2#S3.SS3)
