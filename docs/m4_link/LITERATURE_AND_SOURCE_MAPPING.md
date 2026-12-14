# 本轮实际继承

依据 [DCReg 原文 §4.2](https://arxiv.org/html/2509.06285v1)、[M2 既有源码核验](https://github.com/Liumengjian666/Map-Matching/blob/0cabbf8dd72974950a04aecaa540fccec0564e07/docs/m2_r2_native/LITERATURE_AND_SOURCE_MAPPING.md) 和同目录 direction.hpp 第26–84行。DCReg 的旋转消元仅描述当前线性化。用本项目实际拟海森矩阵适配。保留 X-ICP 对不确定方向的处理原则，不采用其约束优化。沿用 [R8 的 HGMR 原文与实现边界](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md) 及 [R9 对统计的归因](../m4_r9/COVARIANCE_SOURCE_AND_MATH.md)。既有三库 H0/H1 已验证配准链，继续用 R8 的匹配统计，未调 R9 方差。

[Adurthi 2023 Sensors](https://www.mdpi.com/1424-8220/23/8/4010)，DOI 10.3390/s23084010，§2.4、3–4 与[既有 M6 阅读记录](https://github.com/Liumengjian666/Map-Matching/blob/86ca7ed157c69f6e5d448bb4d77cdf126d295b66/docs/m6_recovery/LITERATURE_AND_SOURCE_MAPPING.md)提供相对扫描似然比较的依据。这里不重采样粒子，不实现全局搜索。本轮两侧位移差分是项目假设，论文未提供这一规则的验证。作者完整代码及其许可未全部核实，不宣称作者原版复现或首创。中科院分区未核实。
