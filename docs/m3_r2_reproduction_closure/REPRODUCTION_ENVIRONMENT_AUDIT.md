# 原版环境比较

| 项目 | 本机固定 | 第三方工程记录 | 论文或发布 |
| --- | --- | --- | --- |
| BIEVR Git | ccb78282786c3e191e7bb8a8069f751b42ef759e | 2306022e341e98ce84244f92ba7d26f047b41dbc | 公共 tag 1.0.0 指向 ba8446da92d1b621e5ba2941b9eb776fc58bc173，2026-07-03。arXiv v2 为 2026-07-02，论文具体执行 SHA 未披露 |
| 运行入口 | Noetic ROS1，原始 ROS1 bag 的 process_bag，GCC 9、Ceres 2.2.0 | ROS2 process_bag，转换后的记录 | 作者发布支持 ROS1/ROS2 |
| 雷达/IMU | /ouster/points 和 /ouster/imu，作者 enwide.yaml | 同名配置及同一 LiDAR→IMU 外参 | 同一传感器默认配置 |
| 评价 | evo 最近邻，参考点距误差 RMSE | 估计插值到参考，10 m 对齐位移向量差算术均值 | evo，位置点距 10 m RE RMSE，具体命令未公开 |

2306022→ccb7828 的代码差异限公共消息转换、接口调用、配置解析及常量访问器。新增 point_filter_num 默认为 1，Ouster uint32 t 的秒换算与 0.2 s 上限保持。两个提交间地图实现、优化器、同步器、IMU 与去畸变算法文件没有变动。1.0.0→2306022 的差异涉及构建、CI、Docker 和文档。没有仅靠这两次 diff 判断所有运行字节相同。

保存 ccb7828 既有 TunnelD 轨迹。新增运行使用同一作者版本及默认参数。运行 wrapper 只配置 debug 输出和私有 ROS master。GEODE 通过现有 ROS1 livox_ros_driver 仅引入官方生成 CustomMsg，可读安装不改任何旧工程。算法和地图表示未改动。 [当前作者提交](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e) · [发布](https://github.com/ethz-asl/BIEVR-LIO/releases/tag/1.0.0) · [第三方工程记录](https://rsasaki0109.github.io/lidar_slam/research/enwide-photometric-registration-2026-10.html)
