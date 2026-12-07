# 本次创新科研规划（唯一有效总控文件）
版本：v1.0｜2026-12-07｜科研总控：ChatGPT；执行：Codex；最终研究与投稿批准：用户/导师
基于 M3-R1 冻结提交 c80b1cbe69ae03f9ca75b639713b1b8ca09830ad。
本文件专用于当前 M0–M8 创新路线，取代旧 P62/P63 C+G、P64-Q4 事件恢复优先规划的指导地位；旧文件及实验仅供历史证据，不再作为现行任务指令。禁止删除唯一原始数据或负结果。

## 1. 原始设想与目标
- 核心：去掉不必要的冗余点，维持正常定位精度并降低计算量；识别退化方向，减少重复结构对位置判别的干扰；发现稳定、真实、能约束弱方向或区分竞争位姿的微小几何差异；按需要采用粗细地图表达及联合 NDT 优化。保留普通墙面、地面、顶部的必要强方向约束。几何不足时才研究 IMU 运动保护及候选恢复。
- 研究对象：冻结先验地图 LiDAR/IMU 定位，不是在线建图里程计；现阶段 M0 为 NDT-OMP DIRECT7 + IMU + UKF，ROS1。应用目标 Livox Mid-360 机器狗、长走廊/隧道、Jetson Orin Nano。不得修改稳定机器狗 /home/jian/livox_ws/dog_visual_loc_ws。
- 发刊目标：SCI 中科院三区及以上；创新性与性能须由实证建立，不保证发表。暂定题目 Lightweight Degeneracy-Aware Multi-Resolution NDT Localization with Information-Preserving Point Selection。
- 工程目标：正常场景实际 NDT 输入点数减少 ≥50%，独立参考下各区段及合并 ATE RMSE 增量 ≤5%，正常路径端到端核心耗时争取降低 ≥30%，真实 ROS1 原速持续 10 Hz（报告 P95、积压、延迟、内存；最终测 Orin Nano）。这些为研发目标，尚未全部实现。抗退化必须有连续定位改善，不以 Hessian、单帧排名或合成注入单独证明。完整系统门槛在对应实验前注册，不能事后修改标准。

## 2. 永久科研原则（所有模块强制执行）
1. 每轮先读本文件、上一轮真实报告与源码。一次只批准一个模块。已完成工作不重复；明确具体问题、证据、数学假设、实施范围、对照、指标、预算、验收/停止标准。
2. **先找成熟算法，读原文及公式、作者源码，复现原版或完整关键机制，在作者公开数据及配置中验证；再适配固定地图 NDT；实证指出其不足后，才进行最小数学改进。** 不能仅依据摘要写算法或任意设阈值。每轮检索近期高质量文献及经典方法，登记 DOI、年份、原文版本、源码 SHA/许可、函数/行号、公式对应、作者数据和限制。原文不可得则 BLOCKED；独立实现明确区别于作者原版。成熟方法足够就直接复用，不强行追求每个模块原创。
3. 比较上阶段冻结基线、成熟方法原版/关键机制、固定地图适配版本、最小改进版本；保持数据、点数预算、初值、地图、时标、滤波、线程、评价一致。复现与适配、已读与已运行、假设与证据严格分开。里程计论文结果不冒充先验定位对比。
4. 模块独立 C++ 接口、开关及 Git 提交，可关闭/回退。真实调用链（路径/函数/变量/行号），固定帧→同状态分叉→真实连续回放；诊断模块先只读，后续真正修改定位路径才计性能收益。ROS1 一键 roslaunch + 单行 rosbag 命令，RViz 显示地图、扫描、轨迹及本模块输出。不得把低速回放或核心中位耗时当 10 Hz 部署。
5. 失败先分析具体根因，允许一次有理论依据的有限修正；禁止无边界调参、重复已失败路线和把阶段性失败说成通过。保留负结果、限制与回退。若无法满足全部门槛，由总控明确部分验收或冻结并批准下一步，不擅自推进。
6. 优先公开数据（长走廊、隧道），现阶段不安排用户自采。冻结建图/测试走航，禁止测试 GT/未来帧参与在线估计或地图构建；开发与独立留出按区段/测次分离。无共框则绝对误差条件性，刚体不变净位移仅为运动诊断，不证明完整定位；位置参考不当成六自由度真值。
7. 冗余是已有约束可替代，重复结构是竞争位置难以区分；两者不是同一指标。局部 PSD 信息、精确 NDT Hessian、候选正确性分开。弱方向/微结构必须有真实支撑；零匹配不等于结构不存在；不把噪声、重影、插值增密当真实细节。理论不可辨识时不能凭空创造几何信息。
8. 每轮报告写 PASS/FAIL/BLOCKED、真实结果及文件索引、源码 SHA、统计分子分母、耗时、资源、唯一 NEXT。更新本文件的阶段状态和参考算法复现状态并提交远端回读。任何路线调整注明理由和批准，不覆盖历史事实。

## 3. 固定开发路线及参考算法矩阵
下表是参考入口而非已复现声明。每阶段更新文献、实际复现状态及新增不足证据。期刊分区按投稿时对应年份核实，会议和预印本不套用 SCI 分区。

|阶段|模块目标|优先成熟参考（原版/关键机制优先复现）|研发边界及验收|
|---|---|---|---|
|M0|可靠冻结地图定位底座|NDT-OMP、HDL Localization、FAST-LIO Localization、SuperLoc|时间/外参/去畸变/地图/初值/UKF/ROS1 合同；完整基线；M0已冻结，ENWIDE共框仍开放|
|M1|信息保持冗余点去除|Gelfand 2003；Jiao 2021；EAMC 2023；RMS 2024；Koide 2023/2025；BIEVR-LIO 2026|同预算与成熟采样公平比较，保持目标/梯度/弱向、正常精度、实际提速；退化保真未通过，保留原云索引|
|M2|可靠退化与弱子空间|Zhang经典退化分析；X-ICP；DCReg；SuperLoc；Informed, Constrained, Aligned|统一扰动/单位、Schur、谱间隔、支持、不确定状态；先只读；不能把几何退化直接等同失锁|
|M3|重复结构判别与稳定微小几何|**BIEVR-LIO**（首选）；DR-ICP；DeCOD；FE-LOAM；M3C2/M3C2-EP；Multi-Category Feature|先复现成熟微小结构定义及提取，真实正负对照、共享候选掩码、可见性/未知、弱向与排序改善；无稳定证据不接入优化|
|M4|自适应多分辨率 NDT 联合匹配|BIEVR-LIO；Magnusson 3D NDT；Zhang等 2025 Hybrid Descriptor Matching and Multi-Resolution Manifold NDT；DR-ICP|先成熟多尺度表达及匹配复现，再考虑粗层基础约束+细层差异约束；同尺度/同支撑校准、避免双计数；必须真实改善位姿与连续轨迹|
|M5|退化方向运动保护|X-ICP；DCReg；SuperLoc；Informed, Constrained, Aligned；COIN-LIO（互补观测对照）|先成熟约束/融合适配；短时惯性不等于长期可靠；T13降权负例保留；反射强度非当前默认模块，需另批|
|M6|多候选判别与恢复|Park与Chung；RegScorer；DeCOD；历史D0/E0/T10|候选覆盖、正确性、排序、终检和恢复分开；不能使用GT生成候选；必要时有界搜索|
|M7|计算资源调度|NDT-OMP；RMS；BIEVR-LIO采样；成熟风险触发方法（启动前检索）|复用查询、固定地图离线属性、事件驱动、真实时延/内存及部署，禁止损失前面已验证的约束|
|M8|系统集成与论文|HDL Localization、FAST-LIO Localization、SuperLoc、原生NDT、独立GICP、ICP及MRNDT；合格新方法|同协议完整轨迹、消融、独立自然困难区段、精度/失锁/恢复/时延/RSS/ROS1/Orin；跨传感器结果分开|

### 参考入口（启动前核对完整正文与源码）
- NDT-OMP: https://github.com/koide3/ndt_omp ; Biber/Strasser IROS 2003 DOI 10.1109/IROS.2003.1249285。
- Gelfand Geometrically Stable Sampling for ICP, DOI 10.1109/IM.2003.1240258；Jiao Greedy-Based Feature Selection https://arxiv.org/abs/2103.13090 ；EAMC Error Analysis-Based Map Compression DOI 10.1109/TIE.2022.3219077。
- RMS Redundancy-Minimizing Point Cloud Sampling https://arxiv.org/abs/2312.07337 ，https://github.com/ctu-mrs/RMS ；Koide Exact Point Cloud Downsampling https://arxiv.org/abs/2307.02948 ，2025 扩展 https://arxiv.org/abs/2505.01017 。
- X-ICP https://arxiv.org/abs/2211.16335 ；DCReg https://arxiv.org/abs/2509.06285 ，https://github.com/JokerJohn/DCReg ；SuperLoc https://arxiv.org/abs/2412.02901 ；Informed, Constrained, Aligned https://arxiv.org/abs/2408.11809 。
- **BIEVR-LIO RSS 2026** https://arxiv.org/abs/2604.14421 ，https://roboticsproceedings.org/rss22/p049.html ，https://github.com/ethz-asl/BIEVR-LIO ：体素局部高度图、MID 及地图引导采样、细节残差。最优先；本项目尚未复现，先核实作者参数、GEODE结果及ENWIDE限制。
- **DR-ICP** Journal of Field Robotics 2026 DOI 10.1002/rob.70362：多尺度曲率与法向分析；完整方法/源码尚未核实，取得全文后才复现。
- **DeCOD** https://arxiv.org/abs/2609.36753 （2026预印本）：横截面结构地标及偏移描述子；原版未复现，源码待核。
- FE-LOAM DOI 10.3390/rs17152656 ：时空稳定特征；扫描线假设需评估 Mid-360；原版未复现。
- M3C2/M3C2-EP DOI 10.1016/j.isprsjprs.2021.06.011（EP），https://github.com/3dgeo-heidelberg/py4dgeo ：重复表面变化和误差传播；原版资格待核。
- Multi-Category Feature Extraction and Matching DOI 10.3390/rs17142425 ；多分辨率流形 NDT DOI 10.1088/1361-6501/ae234b ：全文和实现待按阶段核实。
- COIN-LIO https://arxiv.org/abs/2310.01235 ，https://github.com/ethz-asl/COIN-LIO ：T13已报告作者里程计复现，非固定图基线。
- Park与Chung DOI 10.1002/rob.22392 ；RegScorer https://github.com/WHU-USI3DV/RegScorer ：候选概率/一致性参照，原版资格待核。
上述参考不代表无相关前例或已验证创新。M1 的 Gelfand 型对照是适配而非原版，RMS/Koide 未正式复现；M2 的精确Hessian/Schur/历史点面对照不等于 X-ICP/DCReg 原版复现。M3-R2 首先补足成熟机制复现，其他模块启动时同样核查，旧模块缺口留至相应复核/集成阶段，不无限重做。

## 4. 数据与证据等级
- IILABS：DIFF独立建图与OMNI查询、OptiTrack独立参考；正常定位回归，现有677帧已暴露开发样本。
- ENWIDE TunnelS独立建图/TunnelD查询：极端几何退化负面对照，MS60位置参考；跨走航共框未认证；异常点时间、去畸变与地图质量限制保留。不可用净位移模长替代全轨迹。
- FusionPortable Corridor：历史困难窗/候选与合并Leica地图；分站重复性及独立模式标签不足，机制/代理证据。
- GEODE Shield：BIEVR-LIO作者验证的公开场景，优先一个序列做原版复现及结构正对照。独立建图与测试合同未认证前只作里程计/结构机制实验。SuperLoc Corridor01/02及其他公开长走廊作为后续数据候选，先验地图和参考合同先核。
- 不用同一测试走航建图后评价独立定位；不把历史H系列深度相机标签与真实LiDAR混计；合成只做单元测试/压力实验。

## 5. 当前进度（冻结事实与未完成项）
|模块/版本|实际结果|当前决定/证据|
|---|---|---|
|T13前序|反向NDT创新通过UKF影响速度；细图弱轴切换；扩大搜索仍误排；降权困难段净位移误差仅改善1.19%，条件RMSE恶化|负面对照，不进入主算法；cac574cf6733694aa204c05f05c280127b18be91|
|M0/M1-R1|IILABS 677帧49.75→49.70mm；点数削减50.0018%；核心126.46→77.61ms（−38.63%）；隧道后段保真FAIL；ROS输出5.80Hz|M0冻结；M1正常轻量化成果保留，非全场景默认；1d7e72e1a71ff256bb8c8015c40539f9d274fe9b|
|M1-R2|单次邻域探测改善12困难帧P95但33–45s误差增量固定2.018m/自适应1.591m；自适应全数据点数−49.9886%，正常耗时−29.72%；Gate F FAIL|冻结，不继续M1-R3；6e3d1317bed9b5a19bc1fe963ae18f35e8ad858f|
|M2-R1|TunnelD可信单轴957/1069（89.52%），可信轴均≤20°；IILABS代理47/603提示退化、52不确定；复用开销中位≤1.68ms；1890帧逐帧一致；Gate G FAIL|只读诊断可用；不直接控制M1预算或M4；baae76d667765d2e9c24bf0184cacb32b714d2a2|
|M3-R1|21029重复表面、0认证微结构；ENWIDE覆盖4/6，误排纠正0/3；细层排序有益有害；51.03ms；Gate E/F FAIL；329帧只读一致|冻结负面算法，复用资产；c80b1cbe69ae03f9ca75b639713b1b8ca09830ad|
|M3-R2|尚未收到执行报告|唯一获准任务：文献驱动微结构成熟基线复现与适配|
|M4–M8|未启动|待总控逐项批准|

## 6. 唯一 NEXT
M3-R2-LITERATURE-DRIVEN-MICRO-GEOMETRY-BASELINE-AND-ADAPTATION：
先获得BIEVR-LIO原文、作者源码和公式→源码对应，优先复现高度图/MID/地图引导采样的完整关键机制（条件允许原版GEODE单序列）；核查DR-ICP全文、DeCOD/FE-LOAM原始定义；在独立建图的冻结地图中适配成熟机制，以原版/适配/原M3同协议对照。若发现有证据的不足（例如非平面度不等于弱向价值），才提出一个最小数学改进；无有效细结构或缺合格数据则记录边界与BLOCKED，不调阈值制造正样本。保持M3只读，不修改UKF、不启动M4。提交报告、文献公式与源码映射、实际复现与适配结果、结构可视化、候选曲线、运行成本、ROS1入口及本文件状态更新，等待验收。
