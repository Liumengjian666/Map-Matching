# 真实局部表面与高斯地图

沿用已归档的原文及复现范围。分区未核实。没有将成熟表达、特征方向或混合模型登记为原创。

- [Pfreundschuh 等，BIEVR-LIO，2026 预印本](https://arxiv.org/abs/2604.14421v2) 第III节、附录C与表VII–VIII。[BSD三条款作者版本](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e) 中 BIEVR/src/bievr_map.cpp 第114、158、270–313行涉及点矩、法向、像素索引与距离加权。沿用第78节 freeze.cpp 与 map.py 留存的真实有权高度，未复用作者在线建图、采样或迭代求解器。第81节的独立定位结果仅为参照。
- [Stückler 与 Behnke，多分辨率面元地图，JVCIR 2013](https://doi.org/10.1016/j.jvcir.2013.02.008) §4.1，继承[前期记录](../m4_r7/E_MATH_AND_SOURCE.md)的表面统计与尺度选择思想，作者版本 5f1ffbc4d5c2540cf13759f67069b511723a7691，BSD。这里按预测和真实像素选择整父格，无作者完整优化器复现。
- [Eckart 等，HGMR，ECCV 2018](https://doi.org/10.1007/978-3-030-01267-0_43) §4.1–4.2式4–6及算法1。[已有源码核查](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md)，未确认原作者GPU代码许可。继承混合分量责任与统一求解，不用复杂度递归建树。
- [方向来源与实现边界](../m4_open/LITERATURE_AND_SOURCE_MAPPING.md)沿用X-ICP的方向贡献与DCReg的旋转消元，实际为本项目预测父面近似。物理隧道轴只在离线评分使用。

旧G保留粗项切向奖励，U拟补缺失点且资格失败，旧高度优化器使用点到图表残差。此处将局部高度归一为体密度，直接替代父项。第96节只消融稀疏子格均值。尚无充分证据主张新颖性。
