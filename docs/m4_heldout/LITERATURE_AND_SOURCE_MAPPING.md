# 第87节的依据和边界

沿用已核验原文及实现记录，未重跑作者系统，未核实中科院分区。本次检验项目内具体组合，不主张首创。

- [HGMR，Eckart 等，ECCV 2018，§4.1–4.2](https://doi.org/10.1007/978-3-030-01267-0_43)的局部尺度选择、式4–6责任及马氏更新。[来源表](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md)记录作者版本与许可未核实，第三方probreg版本6ffd5969723ab8dfcf6c644039ad399d7f36bdf0，MIT。本实验用[R9中心总体协方差](../m4_r9/COVARIANCE_SOURCE_AND_MATH.md)与离散嵌套格。
- [X-ICP与DCReg的方向机制](../m4_geo/LITERATURE_AND_SOURCE_MAPPING.md)沿用[原文与源码版本记录](../m2_r2_native/LITERATURE_AND_SOURCE_MAPPING.md)。复用Geo父面点的旋转消元，不声称执行作者约束优化，也不把父面代理视为混合似然准确弱轴。过去Geo用冻结图法向和地图锚点，本次用当前未选回波。
- [Olson 2009，相关扫描匹配](https://doi.org/10.1109/ROBOT.2009.5152375)的多峰问题与[旧竞争峰](../m4_peak/LITERATURE_AND_SOURCE_MAPPING.md)。本次只观察固定距离两侧，不选择位姿峰。[留出验证历史依据](../m6_held/LITERATURE_AND_SOURCE_MAPPING.md)包含Fischler与Bolles及Open3D对照源码d40a92d1f0631093bb624a79da2f56242b1be72b，MIT，原双图方案否决位姿种子。本次检验单个父格替换的边际差，既不替换预测也不拒绝整帧种子。
