# 评价口径

作者 TUM 位置为世界系中的 IMU 本体原点。公开 ENWIDE T_imu_prism = [−0.006253, 0.011775, 0.10825] m。使用每帧估计 R_WI 对其旋转并加到 t_WI，再以 evo 1.31.1 对棱镜位置做 20 ms 最近时间关联、SE(3) 旋转与平移对齐。尺寸运动未对齐地另报路径累计长度和净位移，参考姿态四元数为占位，不作为参考姿态。对齐只用于离线指标。

同一 10 m 参考累计路径的帧对同时报告 evo 点距差 RMSE（m）、以名义 10 m 归一化的百分值、以各参考端点弦长为分母的百分值。TunnelD 有折返，参考累计走了 10 m 时端点仍可能靠近，弦长比例会被放大。保留预注册弦长比例，不与名义 RE 或第三方 RTE 混用。评价不尺度对齐。不把日志缺帧视为零误差。 [公开杆臂](https://projects.asl.ethz.ch/datasets/enwide/) · [evo](https://github.com/MichaelGrupp/evo)

第三方当前公开 scorer 使用把估计插到高频参考、0.11 s 双侧间隔、SE(3) 无尺度，以及 10 m 对齐位移**向量差/10 m 的算术平均**。这是另一指标。当前公开脚本应用于本地已有轨迹，得到 55.466 m ATE 和 157.05% RTE。第三方报告在其实际运行中为 58.30 m / 214%，在相同严重失效量级。无法从博客重建所有历史代码版本、下载文件或每次运行参数，不能说这两组数值是精确独立重现。 [第三方工程记录](https://rsasaki0109.github.io/lidar_slam/research/enwide-photometric-registration-2026-10.html) · [所复核 scorer](https://github.com/rsasaki0109/lidar_slam/blob/ceb055ba5702e97900ada8d156aca8090d5ccf46/scripts/score_position_only_trajectory.py)

旧脚本用 150 ms 参考插值筛选及自写刚体 SVD，产生 1,183 个配对和 55.406 m。evo 新协议有 1,173 个配对和 55.405 m。两者区别反映时间关联口径，历史结果未失真。两次报告均为里程计位置评估。

Shield1 按预注册的 60 ms 最近邻关联。1,391 条重叠参考全部配对，约占 5,424 条输出的 25.65%。参考覆盖不到末尾 22.0 s。三种原点解释全部报告。GEODE 的位置参考不用于报告姿态误差。
