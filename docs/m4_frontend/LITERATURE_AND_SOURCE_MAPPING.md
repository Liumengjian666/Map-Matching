# 成熟机制和 H 接入

|来源|本次实际复用|
|---|---|
|Magnusson 3D NDT，NDT-OMP|沿用冻结 1 m DIRECT7、源点和地图、实际 NDT 优化器。M2 在 NDT 配准前读取同一目标体素和原生奖励构成的 PSD 信息矩阵。|
|BIEVR-LIO，作者提交 ccb78282786c3e191e7bb8a8069f751b42ef759e|完全复用 F 的双分辨率 MID 采样、冻结高度图和原版配准。本轮单独复核作者有效点和终点图像像素支持。|
|X-ICP|继承按方向区分可定位性的设计依据。H 只选择成熟前端，未实现 X-ICP 定向的约束 ICP。|
|DCReg|继承弱子空间需要审查的依据。H 没有改变优化器或沿退化方向进行 DCReg 稳定化。|
|已验收 M2-R1 和 M1-R1|冻结 M2 的支持、分割与谱模糊度规则。M1 仅在 H 原生分支开启时可用，提取相同 13 维代理并复用首轮计算的逐点矩阵。|

[BIEVR-LIO](https://arxiv.org/html/2604.14421v2) · [X-ICP](https://arxiv.org/abs/2211.16335) · [DCReg](https://arxiv.org/abs/2509.06285) · [Magnusson 3D NDT](https://oru.diva-portal.org/smash/get/diva2%3A276162/FULLTEXT02.pdf#page=73)
