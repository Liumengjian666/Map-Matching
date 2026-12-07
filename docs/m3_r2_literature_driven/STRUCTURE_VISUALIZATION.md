# 实际数据图形

- [原版细／粗采样](AUTHOR_MID_SAMPLING_ENWIDE.png)。直接捕获作者原始 ROS1 节点发布，保留约 20 s 和 33 s 的真实 TunnelD 灰色注册云、蓝色低密度区域、橙色 MID 引导密集区域。
- [原版里程计](AUTHOR_ENWIDE_ODOMETRY.png)。左图为刚体对齐后作者轨迹和独立 MS60 位置，右图保留全程误差。
- [固定图局部结构与弱项](FIXED_MID_STRUCTURE_AND_WEAK_DIRECTION.png)。上排 ENWIDE 第 244 帧，下排 FusionPortable 第 1350 帧。左为合法高度图查询的原始源点投影与 MID。右为同点切向信息加入前后的弱向局部变化。高 MID 点集中在若干空间片段，其中大量点只改变普通表面约束。无法从该图命名独立认证的接缝。
- [ROS1 回放](ROS1_REPLAY.md)。蓝色为有有效图像支撑的普通结构，绿色为有 MID 支撑并由作者采样规则选入的密集结构，紫色为不能构造合法高度图残差的点。弱空间和实时原生轨迹独立发布。
