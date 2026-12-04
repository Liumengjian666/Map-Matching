# 原创性边界

| 原始工作 | 已有机制 | T3 实际使用与差异 |
|---|---|---|
| [Magnusson 3D-NDT](https://oru.diva-portal.org/smash/record.jsf?pid=diva2%3A276162) | 高斯地图与多尺度配准 | 冻结 1 m 原生 DIRECT7，分别比较 10 cm、20 cm 源叶与粗 2 m 高斯网格。 |
| [X-ICP](https://arxiv.org/abs/2211.16335) | 可定位性分析与受限优化 | 用同一尺度图表逐个解固定弱向位置的强方向条件目标。约束优化已有先例。 |
| [DCReg](https://arxiv.org/abs/2509.06285) | Schur 降耦、物理退化方向 | 以对应面的条件平移信息触发，检查精层允许强方向调整时的有效弱向信息。 |
| [Maalouf、Jubran、Feldman](https://proceedings.neurips.cc/paper/2019/hash/475fbefa9ebfba9233364533aafd02a3-Abstract.html) · [GRAD-MATCH](https://proceedings.mlr.press/v139/killamsetty21a.html) | 有限矩的加权凸表达、梯度近似采样 | 前者用于 T2 区域参考对照。T3 解特征必要性并实测轻量无权重选点，近似矩没有全局定位保证。 |
| [DeCOD](https://arxiv.org/abs/2609.36753) | 结构对齐的细几何弱轴判别 | 复用 R4 有支撑表面及候选差异机制。比较同一模式内弱精修和真实竞争峰。 |

待验证问题为同一弱向位置下保持完整 NDT 的强方向条件解是否能用廉价点集实现，以及该粗解如何支持高分辨率弱向判别。标准 Schur 公式、强块扰动界、定点剪裁鲁棒损失、代表点凸定理和固定强方向精修均已有数学或算法先例。本轮以真实条件剖面、相对轨迹、粗细对照和失败样本定位限制，未登记独立原创性能。
