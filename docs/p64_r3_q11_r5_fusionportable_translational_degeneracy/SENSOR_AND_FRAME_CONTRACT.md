# 传感器与坐标合同

T_AB 将 B 中坐标映射到 A。M 为 Leica 合并地图坐标，L 为录包点云实际输出坐标，I 为 STIM300，G 和 P 为两份已发布轨迹的世界坐标。官方论文用先验图估计 LiDAR 位姿。最终录包 L 与官方参考物理原点的关系须通过真实消息及作者格式核实。PALoc 配置同时设置 saveResultBodyFrame=true 和 useImuFrame=false，发布轨迹须核对具体输出路径。T_MG、T_MP 和两份参考的物理原点尚未认证。

PALoc YAML 注明 extrinsic_R/T 为 LiDAR 到 IMU。官方 ouster00.yaml 给出从传感器到 bodyimu，四元数为 wxyz。官方平移为 (-0.037354, 0.006824, -0.020190) m，PALoc 为 (-0.036897, 0.00787575, -0.0228079) m。如果实际 T_IL 得到确认，则有 T_ML = T_MI T_IL 与 T_MI = T_ML inv(T_IL)。官方标定时间偏差 -0.1370923312060841 s 来自多 IMU 标定，发布 raw 及 refined 数据是否已应用偏置待验证。本轮尚未施加补偿。

PALoc 配置订阅 /os_cloud_node/points 与 /stim300/imu/data_raw，配置128线及10 Hz LiDAR，官方 STIM300 标定为200 Hz。实际字段、点时间单位、扫描时标锚点、SI 单位、重力和逐点去畸变尚未通过真实录包检查。定位初始位姿必须通过扫描重合认证。后续参考只用于评价。

[官方标定目录](https://drive.google.com/drive/folders/1NNh7SyMMKaowRxCGMFQW9Arwqy_4mj1O) · [PALoc 配置](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/config/yaml/fp_os128_corridor_loc.yaml)
