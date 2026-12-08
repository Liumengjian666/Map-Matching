# 成熟机制与前例

|前例|实际继承和差异|
|---|---|
|BIEVR-LIO §III-A/B/C 与 VI-C|继承作者高度图、局部残差和 MID 采样。原版和既有 F 直接用高度目标，G 把这一残差放入单个 DIRECT7 粗叶的法向坐标。|
|Magnusson 2009 §6.1–6.3|继承正则高斯、马氏距离、拟合指数奖励和局部导数。原论文处理分辨率迭代、网格偏移和三线性插值。NDT-OMP DIRECT7 多叶累加具有独立边界行为。|
|HGMR §4|层次各向异性 GMM 利用 PCA 适应性提前停止关联尺度，优化所选层协方差。G 只改一个已关联的粗叶的一维残差。|
|VGICP §III–IV|聚合目标点协方差得到体素分布，联合源协方差与目标协方差。使用作者 CPU 提交 `0e7ec1441c99f7be453db2ea216d5de029387417` 实跑两窗与同状态固定帧。|
|SV-NDT|出版者页面描述超体素和局部结构辅助对应。正文公式未取得，不能凭公开摘要排除更细的等价关系。|
|LSG-CPD §III|表面法向条件的各向异性高斯是直接前例，通过协方差改变点面误差比重，未见对单个 DIRECT7 叶使用高度图残差。|
|可变分辨率 NDT（2022）|按局部曲率和密度调节点云表达，多尺度自适应已有成熟前例。|
|2025 退化多分辨率流形 NDT|DOI、出版社 PDF 入口及可公开索引已查，正文 BLOCKED。不能据摘要判断等价性。|

[BIEVR 原文](https://arxiv.org/html/2604.14421v2) · [Magnusson 第 6 章](https://oru.diva-portal.org/smash/get/diva2%3A276162/FULLTEXT02.pdf#page=73) · [HGMR](https://arxiv.org/pdf/1807.02587) · [VGICP 原文](https://staff.aist.go.jp/shuji.oishi/assets/papers/preprint/VoxelGICP_ICRA2021.pdf#page=1) · [SV-NDT](https://doi.org/10.1017/S0263574714002483) · [LSG-CPD](https://arxiv.org/pdf/2103.15039) · [可变分辨率 NDT](https://doi.org/10.3390/machines10121200) · [2025 流形 NDT](https://doi.org/10.1088/1361-6501/ae234b)
