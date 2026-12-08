# 本次创新科研规划（唯一有效总控文件）
版本：v1.3｜2026-12-08｜科研总控：ChatGPT；执行：Codex；最终研究与投稿批准：用户/导师
基于 M3-R1 冻结提交 c80b1cbe69ae03f9ca75b639713b1b8ca09830ad；本次验收 M3-R2 0cc6f79640aff1f2963b2035727183550815fb46。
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
- **BIEVR-LIO RSS 2026** https://arxiv.org/abs/2604.14421 ，https://roboticsproceedings.org/rss22/p049.html ，https://github.com/ethz-asl/BIEVR-LIO ：体素局部高度图、MID 及地图引导采样、细节残差。最优先；M3-R2 已运行作者 ccb78282786c3e191e7bb8a8069f751b42ef759e（ENWIDE 1186 位姿），TunnelD无论文同序列数值（原误引RunwayD）；固定图高度图/MID 只读适配通过；GEODE Shield1已恢复，作者原版工程正控条件通过（0.296–0.418m）；ENWIDE同传感器正控仍BLOCKED。
- **DR-ICP** Journal of Field Robotics 2026 DOI 10.1002/rob.70362：多尺度曲率与法向分析；完整方法/源码尚未核实，取得全文后才复现。
- **DeCOD** https://arxiv.org/abs/2609.36753 （2026预印本）：横截面结构地标及偏移描述子；原版未复现，源码待核。
- FE-LOAM DOI 10.3390/rs17152656 ：时空稳定特征；扫描线假设需评估 Mid-360；原版未复现。
- M3C2/M3C2-EP DOI 10.1016/j.isprsjprs.2021.06.011（EP），https://github.com/3dgeo-heidelberg/py4dgeo ：重复表面变化和误差传播；原版资格待核。
- Multi-Category Feature Extraction and Matching DOI 10.3390/rs17142425 ；多分辨率流形 NDT DOI 10.1088/1361-6501/ae234b ：全文和实现待按阶段核实。
- COIN-LIO https://arxiv.org/abs/2310.01235 ，https://github.com/ethz-asl/COIN-LIO ：T13已报告作者里程计复现，非固定图基线。
- Park与Chung DOI 10.1002/rob.22392 ；RegScorer https://github.com/WHU-USI3DV/RegScorer ：候选概率/一致性参照，原版资格待核。
上述参考不代表无相关前例或已验证创新。M1 的 Gelfand 型对照是适配而非原版，RMS/Koide 未正式复现；M2 的精确Hessian/Schur/历史点面对照不等于 X-ICP/DCReg 原版复现。M3-R2 已完成作者运行及固定图诊断，但正向机制资格未闭合；其他模块启动时同样核查，旧模块缺口留至相应复核/集成阶段，不无限重做。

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
|M3-R2|作者原版 ENWIDE 1186位姿，20–33s净位移23.902/25.112m，全程刚体对齐位置RMSE55.41m（Table III的4.35m实际为RunwayD；TunnelD未报告，原复现差距判定撤销）；固定图MID及共同支撑高度图纠错0/3；244帧跨组预测差中位44.6mm，MID与弱向变化Spearman 0.094；诊断5.53ms，329帧只读一致，ROS3.47Hz|工程适配PASS；历史B FAIL的论文数值依据撤销，同序列正控未闭合；D/F FAIL，E BLOCKED；GEODE配额、DR-ICP全文、共框和分站限制保留；冻结M3-R1/R2为诊断，不启用权重；0cc6f79640aff1f2963b2035727183550815fb46|
|M3-R2复现闭环|Shield1 5424/5427位姿，三原点ATE 0.296–0.418m，1391配对、尾约22s无参考；TunnelD evo 55.405m；A–C PASS，D/E BLOCKED|Shield1条件性工程正控通过，GEODE作者issue16推荐Shield直接评价（0.296m为优先口径，物理原点仍有限制）；同传感器正控未闭合；683e1733f8fd7bad09ee608dbace9d15ddc26ce2|
|M4|尚未收到实施报告|仍暂缓，先完成已恢复Shield1上的成熟机制消融和固定地图资格；不改变后续M4研究范围|
|M5–M8|未启动|待总控逐项批准|

## 6. 暂缓的下一阶段（v1.1批准，v1.2暂缓；以下为原M4任务留档）
M4-R1-LITERATURE-DRIVEN-MULTI-RESOLUTION-REGISTRATION

M3-R2 阶段收束：保持成熟算法复现/固定图适配成果，微小结构判别未通过，不批准自主M3-R3或将MID/M3权重接入优化。GEODE正控BLOCKED不等于无效；允许一次有限恢复已知录包或官方合法镜像核验，无资产则记录，不阻塞独立M4成熟匹配研究。后续有正控时才重开M3性能验证。

M4先回答匹配模型与尺度是否真实影响退化下的运动估计，不默认微小结构存在。复用T13 GICP在20–33s净位移24.683m、NDT0.436m、MS60 25.112m的开发反例；全段GICP也失败，不把短段模长当完整精度。优先核对 Magnusson 2009 3D-NDT多尺度、Zhang等2025 DOI 10.1088/1361-6501/ae234b（本次全文未核实）、Koide VGICP ICRA2021 DOI 10.1109/ICRA48506.2021.9560835 与官方 fast_gicp（https://github.com/koide3/fast_gicp），Gupta等2023 Revisiting Distribution-Based Registration Methods。Eckart等2018分层GMM https://arxiv.org/abs/1807.02587 作为局部尺度自适应前例，不强制复现GPU算法。先原文/代码/作者关键机制验证，已有T12/T13 MRNDT和GICP对照可复用但需同初值确认，BIEVR固定图诊断只作机制参照。原文或代码不可得则明确BLOCKED，不冒充作者原版。

同状态因果分叉，冻结地图/点云/初值/UKF，比较原生NDT、传统串行MRNDT、独立GICP及成熟VGICP，区分分辨率、对应方式、源协方差、目标函数及支撑变化。固定帧和小连续窗先行；有独立或明确条件参考的正向证据、明确成熟方法不足才批准一个最小NDT多尺度适配原型（不是强制自行设计新公式）。若通过固定帧及正常回归，实际替换单次配准终值进入原UKF，保持一次地图观测提交；不启用M1退化删点、M3权重、T10、T13或M5/M6。M2只读。完整ENWIDE、IILABS、FusionPortable回归及ROS1，实测成本和停止条件。ENWIDE开发目标：20–33s净位移误差降低≥50%，其他预注册区间不得额外恶化>1m、条件横向RMSE增量≤0.30m；IILABS各区段及合并ATE RMSE增量≤5%。这些为新预注册研发目标，非已验证。不得以Hessian变大、单帧候选排名或全程对齐掩盖误差。若成熟方法不足/正向证据未建立则保留边界并停止，不强行构造多层联合目标。M4实际结果需总控验收，M5仍未批准。

本次规划变更仅将M4的前置条件从未通过的M3权重改为独立成熟匹配机制资格，原始创新主线不变。M3-R2报告：docs/m3_r2_literature_driven/REPORT.md（固定提交0cc6f79640aff1f2963b2035727183550815fb46）。总控回读九份核心文件，未独立复跑。后续每轮先读本文件最新远端版本，再更新本文件；不得另建冲突总控。

## 7. v1.2 文献纠错及已执行补验（2026-12-08，历史任务）
总控独立核对 BIEVR-LIO arXiv v2 Table III: https://arxiv.org/html/2604.14421v2 。4.35 m/10.8%是 RunwayD，不是 TunnelD；表III没有 TunnelS/D。§V明确承认ENWIDE Tunnel几何不足时纯几何方法受限。原M3-R2报告与v1.1中“55.41 vs 4.35未复现论文”的结论属于错误序列比较，撤销此比较，不改动实测55.4056m和原报告历史。第三方工程记录 https://rsasaki0109.github.io/lidar_slam/research/enwide-photometric-registration-2026-10.html 报告作者代码2306022、ROS2、enwide配置下TunnelD 58.30m，KatzenseeD约0.24m、FieldS约0.16m；非同行评审、不同版本及评价细节，作交叉线索而非同协议证明。

当时NEXT：M3-R2-REPRODUCTION-CLOSURE（有限补验，不是M3-R3算法研发）。暂缓M4启动。先纠正论文数据映射，核对原作者轨迹坐标/IMU到棱镜杆臂、时标及点时间、作者原始配置/版本，使用evo按位置参考做SE3无尺度对齐及论文10m相对误差，保留未对齐及覆盖率。用一条已报告的同传感器正控（KatzenseeD优先，若现有/官方可得FieldS则可替代）以未修改作者核心代码运行完整序列；预注册误差容差，不追求小数点复刻。GEODE Shield1优先仅检查已有外置盘与官方合法下载资产，配额仍阻塞则不强行下载；若取得可在作者配置下完成一次正控。总新正式轨迹原则上最多3条（一个ENWIDE正控、一个可得GEODE正控、仅明确工程根因修复或版本差异时TunnelD一次复跑），禁止调参匹配GT，不重建固定图、不改M3、不启动M4。正控通过且TunnelD仍差，则将其归为有交叉证据的场景局限而非论文数值复现失败；正控失败则明确工程或版本阻塞；正控不可得则BLOCKED。真实微结构正控仍未闭合，不将原版里程计成功等同固定图判别有效。更新文献映射和验收状态、Git提交/回读后停止，待总控批准恢复M4。保留原v1.1 M4研究范围及全部历史数据。

## 8. v1.3 阶段验收与唯一 NEXT（2026-12-08）
M3-R2复现补验接受为条件性通过的Shield1工程正控，保留Gate D/E BLOCKED和M3固定图性能FAIL。证据固定提交683e1733f8fd7bad09ee608dbace9d15ddc26ce2，docs/m3_r2_reproduction_closure/。总控回读报告、正控CSV、评价协议、资产、归因、时序、源码及results共8文件；另读取完整作者轨迹。GEODE作者与BIEVR作者在 https://github.com/PengYu-Team/GEODE_dataset/issues/16#issuecomment-3734579578 明确Shield单设备可直接对GT评价；因此native 0.295945m作为推荐协议主值、其他两种原点保留敏感性，不认定物理杆臂完全标定。参考配对1391/5424（采样覆盖约25.65%，不是仅25.65%时长），末尾22s无参考。作者估计轨迹542.3002s、累计698.091m、最远345.066m在247.500s、末端距起点0.049m，显示往返可能性，尚未认证独立地图覆盖。录包路径/home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag。KatzenseeD未完整、FieldS未取得；不将Ouster归因完全闭合。执行方提交更新的是旧docs/paper_research_control/下文件而非现行唯一规划；以后必须以research/current-innovation-plan分支本文件为准，实验分支可引用该SHA，不再平行更新旧台账。

唯一NEXT：M3-R2-SHIELD1-MECHANISM-AND-FROZEN-MAP-QUALIFICATION（已有成熟方法的有限正控验证，非M3-R3自主算法）。M4暂缓。优先核对BIEVR原文Table VII，复用已运行的ID完整轨迹；按作者源码原始消融语义最多新增3条作者里程计轨迹：Plane/无图像切向Jacobian/HR，BIEVR/无图像切向Jacobian/HR，BIEVR/有切向Jacobian/HR；核查配置/源码是否提供开关，否则最小显式消融且保存diff，不冒称未改作者代码。与ID比较，控制同样的后端/初始化/线程/输入、图更新、评价，分别检验细节表示、切向导数、地图引导采样的贡献；不调参拟合GT。记录ATE、10m相对运动、轴向误差、输出覆盖、计算和实际点数。若资源不足先两条BIEVR HR消融，Plane单列NOT_RUN；RD暂不强制。以真实作者已有正控而非ENWIDE继续耗时；KatzenseeD仅已有完整资产时按v1.2预注册补跑，不强行下载。

固定图资格：使用Shield1去程独立截断运行并冻结地图和建图姿态，不能使用完整往返里程计姿态或后续滑窗回溯跨边界；从原始回波/原始逐点测距生成粗NDT和作者高度图，不使用测试回波或GT构图。依据估计轨迹、时序和固定地图重叠核实去返程，冻结分割并排除转弯边界和共用扫描，首帧初始化统一且因果，不能从全程BIEVR结果提供测试初值。mapping-only参考只用于离线共框认证（不进入在线地图或匹配），评价返程用同一冻结变换、不得后验逐算法对齐或选原点；不能认证则条件/机制诊断，非独立固定图ATE。同一录包去/返属于非共扫描开发验证，不宣称独立测次。预注册8–12代表帧/候选由因果预测与M2生成，GT仅事后标签；复用M3-R2作者MID及高度图，按同预算对照原生NDT全点、体素、MID NDT、作者平面与高度图同支撑残差，必要时实际作者局部优化验证而不改正式UKF。记录覆盖、候选排序、弱向实际终值、强向约束、两组真实回波稳定性、细节残差、运行成本。存在真实弱向/判别正效益才批准后续M4利用；若无自然误排不宣称纠错，若覆盖/参考不足明确BLOCKED，若无收益则保留边界并停止。禁止新增经验权重、重做ENWIDE全段、正式联合优化、M5/M6。最多一个固定图构建和一次有界机制实验。报告、原版消融、分割/冻结证据、候选结果、实际结构图、运行成本、ROS1适配状态和本文件更新后停止。全部科研目标及M3失败事实保留。

## 9. v1.3 执行回填 · Shield1 作者机制与固定地图资格

本轮实际提交 `0beef573d41f3da4620801b8b7bc4eedc2191b82`，报告位于 `docs/shield1_mechanism/REPORT.md`。Gate A–D PASS，Gate E BLOCKED。以下记录待科研总控验收，未批准下一模块。

- **BIEVR-LIO 复现状态**：GEODE 作者建议 Shield 直接使用公开位置参考。native 为优先口径，1391 条配对，末尾约 22 s 无参考。新增三条完整作者等义消融。平面 HR 和高度图无切向导数 HR 均发散。高度图加切向导数 HR 的 native ATE 0.325 m，论文 0.401 m。已继承的原版 ID 为 0.296 m，论文 0.256 m。A/B 显式将关闭分支的图像雅可比置零，保留作者源码差异。ENWIDE 同传感器正控继续 BLOCKED。
- **采样及局部信息**：去程共 2400 帧的 C/D 同窗口比较，作者 ID 的平均匹配输入点数减少 63.1%，核心平均耗时由 18.68 ms 降至 12.08 ms。全程名义 10 m RE 从 2.21% 略升至 2.25%。相同高度残差及稳健权重下，切向雅可比在 9/10 个冻结图帧提高局部轴向曲率。绝对精度仍需独立证据。
- **固定地图参考资格**：使用独立截断去程的 2400 个积分帧和 56,862,207 个回波构建 NDT 和作者高度图。返程捕获的去程段与独立捕获逐字节一致。返程没有地图更新。同一采集往返属于不共扫描的开发验证。共框仅拟合 673 个去程位置，近共线导致绕隧道轴的旋转弱可约束。
- **固定图验证边界**：10 个返程预注册帧已实跑，严格 60 ms 参考仅 1 帧，0.40 s 双侧插值敏感性仅 3 帧。M2 仅在 500 s 产生多槽候选，弱轴偏离物理轴约 84.8°；该帧缺参考。尚无可靠固定图自然误排纠正或可泛化精度优势。没有新增 M3 选点算法、候选恢复、UKF 改动或 M4 试验。

唯一 NEXT：等待科研总控验收上述证据。M4 继续暂缓。 [固定提交报告](https://github.com/Liumengjian666/Map-Matching/blob/0beef573d41f3da4620801b8b7bc4eedc2191b82/docs/shield1_mechanism/REPORT.md)
