# 继承与等价检查

[HGMR，Eckart等，ECCV 2018](https://doi.org/10.1007/978-3-030-01267-0_43)，§4.1及算法1以最小特征值占迹衡量局部复杂度，§4.2式4–6使用责任与马氏更新。[R8来源](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md)记录原作者GPU版本与许可未核准，第三方probreg 6ffd5969723ab8dfcf6c644039ad399d7f36bdf0 MIT。沿用项目离散1米与0.5米实现，不声称原版复现。

[X-ICP，IEEE T-RO 2024](https://arxiv.org/abs/2211.16335)的点面方向贡献和[DCReg §4.2](https://arxiv.org/html/2509.06285v1)旋转消元，沿用[第61节记录](../m4_geo/LITERATURE_AND_SOURCE_MAPPING.md)。同作者后续[检测入口](https://github.com/leggedrobotics/perfectlyconstrained/blob/0fbe4175ea205a271f85287abfd8048e5f7dd32a/libpointmatcher/pointmatcher/ICP.cpp#L2071) 0fbe4175ea205a271f85287abfd8048e5f7dd32a，顶层MIT，子库按自身许可。只继承项目父面资格代理，不使用作者约束求解。未核实分区，不主张原创。

第64节补偿双洞已跑A、H0c和局部法向选区，未跑本次常开及资格开放组合。第83节研究高度图，第87节只开放探针判别的父区，第88节冻结逐点归一化。R9原三库和第69节Shield1的H1c不满足同图同输入要求。无等价完整双洞记录，不重复作者实验。
