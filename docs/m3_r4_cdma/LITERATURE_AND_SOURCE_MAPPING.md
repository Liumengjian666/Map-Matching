# 成熟前例和本轮源码

|工作|本轮核对的机制|源码与证据边界|
|---|---|---|
|BIEVR-LIO，RSS 2026，DOI 10.15607/RSS.2026.XXII.049|§III-A 高度图真实像素与范围权重，§III-B 式 (9) MID，§III-C 式 (10)–(12) 高度残差及 LM，补充 §VI-C 式 (15)–(19) 像素梯度和姿态链式法则|BSD 3-Clause，作者 `ccb78282786c3e191e7bb8a8069f751b42ef759e`。 `BIEVR/src/bievr_map.cpp:300–395` 范围权重、平滑和 MID。`BIEVR/src/preprocess.cpp:68–168` 变换、粗格、局部密集预算。`BIEVR/include/bievr_lio/ls_optimizer.h:60–148` 像素采样和导数，`BIEVR/src/ls_optimizer.cpp:18–196` 原 LM。复用既有 Shield1 成熟短窗和原优化器。 [原文](https://arxiv.org/html/2604.14421v2) · [作者树](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)|
|X-ICP，IEEE T-RO 2024，DOI 10.1109/TRO.2023.3335691|实际点面法向和力矩投影到平移与旋转约束方向，强度分类后进入配准约束|作者项目页有方法和数据入口，可审计源码 SHA/许可未核实。当前用的是冻结 M2，不冒作 X-ICP。 [作者原文](https://arxiv.org/abs/2211.16335v4) · [项目](https://sites.google.com/leggedrobotics.com/x-icp/home)|
|LP-ICP，2025，arXiv v3|§IV-A 式 (9) 单次对应沿方向贡献已是 $(J_i v_j)^2$，式 (10) 汇总，式 (12) 讨论绝对值版本并与 X-ICP 对照|作者公开仓头 `e5169bb8bf8b16eedc821164ffc35d1e8e6e8106` 标 MIT，README 明确未发布实现。本轮只引用公式。 [原文](https://arxiv.org/html/2501.02580v3) · [作者发布状态](https://github.com/xuqingyuan2000/LP-ICP/tree/e5169bb8bf8b16eedc821164ffc35d1e8e6e8106)|
|DALIO，IEEE/ASME T-Mech 2026，DOI 10.1109/TMECH.2026.3743676|§IV-B.1 Algorithm 1 累积批次匹配雅可比信息，当最弱方向过阈值时停止。融合复用在线对应。自适应方向预算和多尺度图已有先例|公开展示仓头 `9d27f2f97ad00b98d657af3bdb4cf98611553bf2`，算法实现单独受申请限制。未取得源码及许可。 [原文](https://arxiv.org/html/2611.40511v2) · [展示仓及申请说明](https://github.com/hku-mars/DALIO/tree/9d27f2f97ad00b98d657af3bdb4cf98611553bf2)|
|EAMC，IEEE TIE 2023，DOI 10.1109/TIE.2022.3219077|针对三维激光定位的离线地图信息压缩为直接前例。区别在本轮冻结原图，额外存少量分组切向几何信息以排序源点。|IEEE 摘要及题录可确认，本轮检索的正式全文和作者源码不可核验。具体公式及实现标 BLOCKED。 [IEEE](https://ieeexplore.ieee.org/document/9942930)|
|DCReg、RMS、Koide、M3C2 / EP、DeCOD|分别提供方向分解、冗余选择、局部二次项保真、独立几何重复性/不确定性、横截面可辨性的前例|沿用上一轮文献对照与复现界限。 [继承映射](../m3_frozen_map_closure/LITERATURE_AND_SOURCE_MAPPING.md)|

方向投影、自适应采样和离线属性的组合已有前例。本轮只检验冻结图内，来自互斥构图扫描的纯切向属性能否在固定预算下把实际源点分到更可靠的方向结构，并用独立分组及真实终值分别检验。这个问题的实验效果和独立新颖性需分别判断。对应年度官方中科院期刊分区未取得，沿用上一轮未核实状态。

本轮 [attributes.hpp](attributes.hpp) 只读冻结回波并构建属性，[shadow.hpp](shadow.hpp) 使用同状态源点池做预算和方向对照，`Probe::run` 按原作者 ID 的实际点集逐元素核对分组身份。`Pool::select` 只变更密集格优先级。`match` 使用作者库 `LsqRegistration`。实现保留已归档的完整状态交接，`adapt.py` 将影子计算加到所选帧的历史观察提交之后，并传入提交前的预测副本。
