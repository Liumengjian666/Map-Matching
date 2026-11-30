# 成熟部件与本轮证据

| 机制 | 来源及实现边界 | 本轮结论 |
|---|---|---|
| 严格强子空间优化、弱轴搜索 | 继承 Q11 五维 DIRECT7 和 H0/H1。强方向保护对照借鉴 EAMC 与 Gelfand 的覆盖、类型分组和方向贡献 | 同截止预算下提高可用候选数量，已有成熟思想 |
| 有限平面首次求交 | 成熟 Ray Casting，有限 PCA 切平面在点图无投射历史时仅给出几何提议 | 缺图时产生伪命中，未达到真实冲突认证要求 |
| 先验束似然和遮挡处理 | Thrun 束模型的命中加均匀离群子模型。缺失状态区分参考 OctoMap 的占据、自由和未知区语义 | 稳健归一化与删失属于已有机制 |
| 共源 ID 几何判别 | 共享源点公平比较与不要求目标细结构相同。新增共同有效状态及空间块门槛 | 已知有限面控制可证伪；真实自然数据尚无可信排序收益 |
| 强方向保护及联合精修 | 最差广义信息阈值、既有采样和有界鲁棒联合残差 | 模拟上验证 R4 机制，实际定位增益未通过 |
| 自然隧道结构复现 | GEODE 原发布提供 Leica 位置和杆臂转换。DeCOD 的离线地标数据库按去程与回程相隔至少 30 秒并禁止共享扫描 | 可参考独立去回覆盖，但现有 GEODE 资产的压缩图及位置数据无可靠姿态参考，不能作为已认证先验 |

现阶段可验证的研究缺口是，在保持强方向约束的条件下，怎样为同一批实际射线获得足以比较弱空间候选的独立覆盖证据。现有精确模拟无法证明针对真实数据的差异模型具有原创贡献。

[EAMC 原文](https://doi.org/10.1109/TIE.2022.3219077) · [Gelfand 原文](https://cs468.stanford.edu/papers/stabicp/) · [Thrun 束模型原文](https://robots.stanford.edu/papers/thrun.probrob.pdf) · [OctoMap](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/hornung13auro.pdf) · [GEODE 官方数据及坐标协议](https://github.com/PengYu-Team/GEODE_dataset) · [DeCOD §IV-A](https://arxiv.org/html/2609.36753v1)
