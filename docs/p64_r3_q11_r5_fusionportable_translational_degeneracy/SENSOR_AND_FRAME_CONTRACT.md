# 传感器与坐标合同

2026-12-04。真实原始录包的 `os_sensor` 点云为 128×2048，`t` 为 UINT32，`imu_0` 为 STIM300。110 帧实测两话题中位周期约 0.1 s 和 0.005 s。点时间原始值存在大跳变，110 帧中第一线有 107 帧出现两次、3 帧出现三次超过 0.1 s 的正跳变。逐点时标的解析与 LiDAR/IMU 时间偏置认证仍待完成。试跑只采用消息头时标和官方 option 1 的旋转转换。正式使用 LiDAR 到 IMU 的完整刚体变换及参考原点之前，当前数值按发布坐标残差记录。

T_AB 将 B 中坐标映射到 A。M 为 Leica 合并地图坐标，L 为录包点云实际输出坐标，I 为 STIM300，G 和 P 为两份已发布轨迹的世界坐标。官方论文用先验图估计 LiDAR 位姿。最终录包 L 与官方参考物理原点的关系须通过真实消息及作者格式核实。PALoc 配置同时设置 saveResultBodyFrame=true 和 useImuFrame=false，发布轨迹须核对具体输出路径。T_MG、T_MP 和两份参考的物理原点尚未认证。

PALoc YAML 注明 extrinsic_R/T 为 LiDAR 到 IMU。官方 ouster00.yaml 给出从传感器到 bodyimu，四元数为 wxyz。官方平移为 (-0.037354, 0.006824, -0.020190) m，PALoc 为 (-0.036897, 0.00787575, -0.0228079) m。如果实际 T_IL 得到确认，则有 T_ML = T_MI T_IL 与 T_MI = T_ML inv(T_IL)。官方标定时间偏差 -0.1370923312060841 s 来自多 IMU 标定，发布 raw 及 refined 数据是否已应用偏置待验证。本轮尚未施加补偿。

PALoc 配置订阅 /os_cloud_node/points 与 /stim300/imu/data_raw，配置128线及10 Hz LiDAR，官方 STIM300 标定为200 Hz。实际字段、点时间单位、扫描时标锚点、SI 单位、重力和逐点去畸变尚未通过真实录包检查。定位初始位姿必须通过扫描重合认证。后续参考只用于评价。

[官方标定目录](https://drive.google.com/drive/folders/1NNh7SyMMKaowRxCGMFQW9Arwqy_4mj1O) · [PALoc 配置](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/config/yaml/fp_os128_corridor_loc.yaml)
