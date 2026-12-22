# 复用边界
沿用[既有核验](../m4_corridor/LITERATURE_AND_SOURCE_MAPPING.md)的NDT-OMP，5495fd9214945afcb4b35d5a1da385e405c52bf9，BSD-2-Clause。实际项目派生文件m1_r1_ws/run/m1-build/pclomp/ndt_omp_impl.hpp 68–69及514–552行，单叶奖励−d1 exp(−d2 eᵀQe/2)。Linear仍使用混合地图α、Q与原步长，不能等同原生A。既有R8、R9改变分辨率或协方差，第87节只改所选叶，均保留逐点分母。

[Eckart等HGMR，ECCV 2018，式4–6](https://doi.org/10.1007/978-3-030-01267-0_43)的后验分配和固定责任马氏更新见[原文与版本限制](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md)。未取得可核验作者版本，沿用项目规则体素实现。对数混合目标的归一化和离群底有成熟依据，当前检验是项目受控消融。未主张原创或新增作者复现。
