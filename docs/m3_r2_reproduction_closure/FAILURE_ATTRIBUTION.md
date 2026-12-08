# 复现归因

1. **指标引用已纠正。** RunwayD 才对应论文的 4.35 m / 10.8%。论文没有给出 TunnelD ATE。TunnelD 既有原版轨迹经 evo 复算为 55.405 m。
2. **Shield1 支持原版复现链能正常工作。** 原版连续输出 5,424/5,427 帧，三种预先确定的评价原点解释均低于 0.52 m 的探索性数值门槛。参考原点未完全认证，按条件性正对照登记。论文的 0.256 m 未在本次协议中逐位复现。
3. **TunnelD 的原始记录未发现点云消息时标倒序。** 两次同步拒绝对应扫描起点与当前 IMU 队首重叠不足。仅凭日志不能认定其为持续数十秒漂移的成因。原版核心未见必须修改的工程错误。
4. **现有证据更支持 ENWIDE Tunnel 的几何信息局限。** 作者明确列出该场景局限，独立 ROS2 工程结果 58.30 m 与本次 55.405 m 同量级，作者源码可在 Shield1 正常跟踪。Shield1 使用 Livox/gamma，无法单独排除 ENWIDE/Ouster 专属适配因素。仍需 KatzenseeD 或 FieldS 的同传感器正对照来约束归因。
5. **研究范围。** 以上属于在线里程计。Shield1 用于检查真实微小结构及原版采样。冻结地图候选判别和 M3 的独立增益仍待验证。

[原论文](https://arxiv.org/html/2604.14421v2) · [第三方工程记录](https://rsasaki0109.github.io/lidar_slam/research/enwide-photometric-registration-2026-10.html)
