# 传感器和坐标合同

## 独立精度试验

IILABS Nav A 先验图来自 DIFF 独立走航，查询为不同采集 OMNI Livox Mid-360 源回波。沿用生产端冻结的 `T_map_world` 和 `T_base_lidar`。光学动捕使用官方原始 `/natnet_ros/eve/pose`，世界坐标为 `world`。按 q2 原规则做有效时间括号和 SLERP，计算 `T_map_lidar = T_map_world @ T_world_base @ T_base_lidar`。只有完成盲估计及 SHA-256 后才读取动捕。官方原始包 SHA-256 为 `4d2cb85d45765292f3c101d5d3ad39630138c125bc6c6536201fe803d3d49ea1`。历史采用 0.4612 m 杆臂，12 个预定新帧以及三个历史帧全部具有合法括号。查询时基和外参使用历史认证合同，新位姿绝对误差以条件系统误差解释。±5 ms 时钟与 5 mm 杆臂／地图起点扰动作为敏感性试算，不能当作实测同步界。 [官方动捕](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/ground_truth/) · [实际参考及敏感性](INDEPENDENT_REFERENCE_MANIFEST.csv)

三个区域的物理方向以历史物理法向场为输入。地图弱轴不是统一走廊 X 轴，三个窗口存在不同的相对约束强弱。新帧来自既有区域，不能当作新采集。配对三种弱向种子只算一个帧，姿态与横向由同一历史粗位姿保护。另以固定横向和偏航干预单列测试。

## 真实连续鲁棒性对照

FusionPortable 读取和 T5 一致的真实 LiDAR、IMU 与冻结地图。各分支在扰动前的完整 16 维状态和完整协方差按位相同。只比较未扰动因果分支、共同注入的真实滤波状态以及正常无注入分支，继承 T5 未完全闭合的公开时钟和绝对参考合同。使用地图 X 轴记录冻结注入及恢复量，实际降权或拒绝沿每帧可观测性检验产出的地图坐标弱轴。UKF 接收地图位置 XYZ（m）和单位四元数 WXYZ。旋转形参为归一化四元数分量，0.001 的噪声项不能解释成弧度方差。位置噪声基准为 0.01 m²。下调向量只在位置三维块内，协方差增加 0.99 m²。完全拒绝采用六维投影，在保持位置横向和四元数观测的同时保留跨状态协方差。每扫描更新至多一次。 [上游 HDL](https://github.com/koide3/hdl_localization) · [T6 FusionPortable 合同](../p64_r3_q11_r5_t6_incremental_geometric_information/SENSOR_AND_FRAME_CONTRACT.md)

H307 与 H515 使用公开 Azure Kinect Hard 历史固定姿态与相同真实源回波。Koide 批处理注册轨迹作为地图相关代理标签。H307 显示有误排名的耦合问题，H515 只能确认网格边界误排。此处不合并独立动捕精度或纵向退化证据。 [个案资格](CANDIDATE_QUALIFICATION_RESULTS.csv)
