# 关键依据与复现范围

Alexander Fabisch, [gmr: Gaussian Mixture Regression](https://joss.theoj.org/papers/10.21105/joss.03054.pdf), Journal of Open Source Software 6(62), 3054, 2021，[DOI](https://doi.org/10.21105/joss.03054)。软件论文以条件分布处理多模态回归，无本文隧道定位结论。论文CC BY 4.0，[作者库](https://github.com/AlexanderFabisch/gmr/tree/1ffc5413241fdd7e10db439a9101b56845bf32fe) BSD-3-Clause。gmr/gmm.py 433–478 GMM.condition用输入边缘似然更新混合先验，gmr/mvn.py 513–548 condition用回归矩阵更新条件均值、协方差。运行作者方法与直接密度比对，两个构造输入最大差2.67×10⁻¹⁵，积分均为1，见GMR.txt。该检查只验证条件分解，未把回归库作为在线配准器。未核准期刊当年中科院分区。

沿用[第89节来源](../m4_open/LITERATURE_AND_SOURCE_MAPPING.md)的HGMR、X-ICP和DCReg核验，项目固定地图与作者原系统边界不变。旧G见51a74bbb2的docs/m4_surface_ndt/FAILURE_MECHANISM.md，采用局部法向替换并保留原生切向项。[早期高度投影](../m4_tproj/MATH_AND_SOURCE.md)直接限制额外导数。这里替换每个父格的条件概率，保留分母的横向导数。未找到已做的同合同实验。概率分解及其数值计算不主张原创。
