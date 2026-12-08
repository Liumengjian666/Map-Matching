# 作者消融重建协议

| 臂 | 作者表 VII 路线 | 采样 | 图像值 | 图像切向雅可比 |
|---|---|---|---|---|
| A | Plane / HR | 0.10 m | 关闭 | 关闭 |
| B | BIEVR / HR | 0.10 m | 开启 | 关闭 |
| C | BIEVR / HR | 0.10 m | 开启 | 开启 |
| D | BIEVR / ID | 0.10 m + 普通区域 0.50 m | 开启 | 开启 |

作者 SHA ccb78282786c3e191e7bb8a8069f751b42ef759e 内已有 `preprocess.informed_sampling`、`optimization.img_residual`、`optimization.img_jacobian` 配置读取逻辑。无单独发布的 Table VII 配置。将 `I_Jac` 显式初始化为零，避免 `img_jacobian=false` 的矩阵乘法读取未初始化值。保留 patch。本轮的 A/B/C 是作者等义消融加仪表，D 的全程轨迹来自继承的原版实际运行，D 的逐帧计量来自本轮独立截断前缀。

各臂共用输入点、原始 Livox 消息与 IMU、gamma 外参、时标、去畸变、初始化、地图更新和惯性后端。Plane 控制仅替换匹配残差，保留同样的主平面估计及底层图更新代码。它无高度图残差支撑门槛，因此 A/B 全轨迹对比还可能涉及支撑差异，固定帧结果以共同支撑另报。B 与 C 使用相同高度残差与像素掩码。在同位姿同点上，B/C 仅切向项造成雅可比差异。由于其后因果位姿变化，完整反馈轨迹可能导致不同关联、地图和耗时。

Table VII Shield1 的两条无切向导数臂标记失败，C 与 D 的 ATE 为 0.401/0.256 m。作者登记 C/D 为 13,907/5,039 个匹配输入与 15.7/12.8 ms，每机时间仅作量级参照。未开展 RD。 [原文 III-A–C、IV-B、附录](https://arxiv.org/html/2604.14421v2)
