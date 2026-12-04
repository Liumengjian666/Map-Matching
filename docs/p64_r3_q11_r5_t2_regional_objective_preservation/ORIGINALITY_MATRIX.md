# 原创性对照

| 原文或实现 | 已有机制 | T2 的使用与验证 |
|---|---|---|
| [Magnusson，3D NDT](https://oru.diva-portal.org/smash/record.jsf?pid=diva2%3A276162) | 离散高斯地图、牛顿配准与粗细尺度 | 沿用冻结 DIRECT7，分别改变源体素和目标高斯网格，直接观察次峰漏检。 |
| [Maalouf、Jubran、Feldman，2019](https://proceedings.neurips.cc/paper/2019/hash/475fbefa9ebfba9233364533aafd02a3-Abstract.html) | 加权有限特征的 Carathéodory 表达与分组压缩 | 采用同一原理，用原生 NDT 多位姿处的代价、导数和曲率拼接为有限特征。算法保持采样均值，跨 DIRECT7 边界的目标误差需实测。 |
| [Gelfand 等，2003](https://gfx.cs.princeton.edu/pubs/Gelfand_2003_GSS/stabicp.pdf) · [GRAD-MATCH](https://proceedings.mlr.press/v139/killamsetty21a.html) | 几何方向稳定性采样和梯度近似采样 | D5/D6 保留 T1 算法。T2 对比同点数体素、三种随机空间配额、无权重和非负加权代表。 |
| [DCReg](https://arxiv.org/html/2509.06285v2) · [X-ICP](https://arxiv.org/abs/2211.16335) | 退化方向、强弱分解及约束优化 | 强方向保护已有先例。本轮验证固定图表的强方向代理与六维重关联是否一致。 |
| [PALoc](https://ram-lab.com/papers/2024/PALoc.pdf) · [DeCOD](https://arxiv.org/abs/2609.36753) | 退化先验地图定位和细结构位移判别 | 复用冻结 R4 有支持表面与候选细几何判别。独立高精度地图和实际光束采样分开。 |

潜在研究问题是退化触发下能否以更少原生观测共同保持区域目标、生成弱向候选并保护强方向。有限维上界、非负最小二乘、粗到细定位和原生权重接口均属于成熟机制。当前区域内重关联误差、粗候选漏召回和准备成本仍限制实际优势。本轮没有登记独立创新结论。
