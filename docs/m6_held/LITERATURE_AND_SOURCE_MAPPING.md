# 验证的依据及边界

- Fischler 与 Bolles，1981，Communications of the ACM，[Random Sample Consensus（随机抽样一致性）](https://doi.org/10.1145/358669.358692)，[原文](https://www.sri.com/wp-content/uploads/2021/12/ransac-publication.pdf)。小样本确定模型，再用一致集验证；独立抽样假设下 m 次命中概率 1−(1−w^s)^m。本阶段没有套用独立性公式计算置信度，也未运行原论文实验。
- [Open3D（开源三维库）Registration.cpp 第279–308行](https://github.com/isl-org/Open3D/blob/d40a92d1f0631093bb624a79da2f56242b1be72b/cpp/open3d/pipelines/registration/Registration.cpp#L279-L308)，MIT许可。抽样对应后先廉价检查，变换点云再作全体验证。这是参考实现，未保证互斥，不是前述论文的作者实现。
- Adolfsson 等，2022，[CorAl（基于微分熵的配准质量评估）](https://arxiv.org/abs/2205.05975)，本次按预印本v1式5核对合并与单独点云熵之差。启发是分开评价求解与可信性。本阶段没有移植其分类器、训练或复现论文性能。未核准配套代码版本和许可，不给预印本标分区。
- 项目内复用见上级目录 m6_seed（Olson 与 Cartographer 相关搜索依据）、m6_rt_seed（稀疏表）、m4_r9/mix9.cpp 第78–178行（中心协方差、互斥混合、离群底及真实支撑）。均以 f264ee31aff8349e90a4218737b2c346d7be9bbd 树为准。R7的E曾计划提议与验证分点，但原精修收益未过，未实现。旧R以同池高度残差和短时传播判别，见86ca7ed15的 docs/m6_recovery/TEMPORAL_SCORE_DEFINITION.md。这里用互斥编号验证查表位移，既不构造精修步也不累积历史评分。与成熟思想有交叉，不宣称原创或给出未核准分区。
