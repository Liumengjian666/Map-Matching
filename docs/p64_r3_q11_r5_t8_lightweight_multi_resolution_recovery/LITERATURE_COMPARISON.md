# 原文逐机制对照

版本以链接实际核查版本为准。阅读范围覆盖方法、损失、筛选／优化步骤和代表性实验设置。没有把标题相似性当作机制等价证据。

| 原文及核查位置 | 方向与候选 | 逐级筛选／上界 | 事件与 IMU | 与 T8 的边界 |
| --- | --- | --- | --- | --- |
| Magnusson，*The Three-Dimensional Normal-Distributions Transform*，Örebro Studies in Technology 36，2009，ISBN 978-91-7668-696-6。§6.3.3、§10.1 | 用三维 NDT 逐级改善较坏初值 | 从大格逐次到小格，前一层位姿成为后一层初值；插值处理单元离散影响 | 非 NDT-UKF 退化恢复策略 | C 的多尺度 NDT 已有先例。T8 需保护多个弱向候选，分辨率变化本身无创新。 [原文](https://oru.diva-portal.org/smash/get/diva2%3A276162/FULLTEXT02.pdf#page=85) |
| Zhang、Kaess、Singh，ICRA 2016，§IV–V、式 15–17、算法 1 | 特征向量拆分，强向优化、弱向采用预测的 solution remapping | 每次局部优化，无多峰全局保证 | 预测进入估计弱方向 | 强弱子空间划分已解决。T8 只验证跨弱槽避免重算条件强解。 [原文](https://www.cs.cmu.edu/~kaess/pub/Zhang16icra.pdf) · [DOI](https://doi.org/10.1109/ICRA.2016.7487211) |
| Tuna 等，X-ICP，T-RO 40，452–471，2024，§V 信息分析、§VI-A/B 约束优化 | 依据对应对主特征方向分级，用约束控制 ICP 更新 | 局部强弱方向约束，无 DIRECT7 候选区间比较 | 依几何局部可定位性切换约束 | 正常方向保护和弱方向限制已成熟。实质比较对象是跨盆地重定位而非局部漂移约束。 [原文](https://www.research-collection.ethz.ch/bitstream/20.500.11850/641538/4/TRO_journal_turcan_tuna.pdf#page=10) · [DOI](https://doi.org/10.1109/TRO.2023.3335691) |
| Hu 等，DCReg，arXiv:2509.06285，§4.2–4.4、§5、§6.3、§7.5.1 | Schur 消去旋转和平移耦合，有方向化预条件 | 稳定观测病态方向并用 PCG 优化，未提供每个跨盆地的 DIRECT7 奖励上界 | 条件数判定病态。走廊组件消融使用 10 m 限距，不能作为未修改观测的自然失锁证据 | Schur 与条件分析非创新。只有跨候选的复用和安全保护是待验证差异。 [原文](https://arxiv.org/html/2509.06285) |
| Zhao 等，SuperLoc，arXiv:2412.02901，§III-A/B/C，式 4、表 I、图 2 | 对应点法向和力臂分析逐方向可观测性，方向标签计数形成置信度 | 去畸变/匹配前风险预测与优化融合 | 歧义风险相关扫描匹配及先验/IMU 融合 | 事件前风险评估是成熟能力。其同传感器可信度不等于跨原生 NDT 模式上界。 [原文](https://arxiv.org/html/2412.02901) |
| Yang 等，RegScorer，ISPRS JPRS 233，266–277，2026，Method 与图 2 | 已有候选变换逐项得到单值质量分，学习空间距离和特征相似性的冲突 | 对外部产生的候选重排序，无候选生成或目标认证上界 | 点云对输入，给定候选质量，无 UKF | 任务中的 RegScore 与历史本项目引用实际为 RegScorer。重排重复场景候选已有先例，T8 不移植学习冲突打分。 [原文](https://www.sciencedirect.com/science/article/pii/S0924271626000420) · [DOI](https://doi.org/10.1016/j.isprsjprs.2026.01.034) · [官方代码](https://github.com/WHU-USI3DV/RegScorer) |
| Olson，ICRA 2009，§III/§V-E.3–F | 2D SE(2) 相关匹配，用先验限定可行区域 | 高分辨率格最大池化构成粗层上界。超过已有精层最佳才继续 | 受命令/轮速/视觉运动估计影响的先验搜索域 | 与“粗层上界后精查”在算法思想上等价。区别仅可能来自保留每个 DIRECT7 多叶奖励和条件强域的界。 [原文](https://april.eecs.umich.edu/media/media/media/pdfs/olson2009icra.pdf) |
| Hess 等，ICRA 2016，§V-C 算法 2/3 | 2D 子地图离散位姿、有界平移与角度匹配 | 分支定界，以栅格上界剪枝，再局部细化 | 服务实时闭环 | 粗格最大值上界与提前终止均已成熟。地图概率占据和 DIRECT7 高斯求和的界不能互换。 [原文](https://research.google.com/pubs/archive/45466.pdf) |
| Yang、Li、Campbell、Jia，Go-ICP，TPAMI 38(11)，2016，§3.1–3.3、式 7/8 | 分支覆盖 SE(3)，局部 ICP 改善当前上界 | 距离函数和点位姿不确定性半径给定界，保留全局最近点目标性质 | 无滤波触发 | 用位移半径和反三角做界是直接先例。T8 差异是各不同协方差下、多叶可达集和强条件约束的实现。 [原文](https://jlyang.org/tpami16_go-icp_preprint.pdf) · [DOI](https://doi.org/10.1109/TPAMI.2015.2513405) |
| Campbell、Petersson，GOGMA，CVPR 2016，arXiv:1603.00150，§4.1–4.2、定理 2 | 搜索 6D 刚体位姿，球冠加平移球包络 | 各向同性 GMM 的 L2 距离，以成对残差下界构造高斯和的界，局部优化提供可行解 | 无在线恢复滤波 | 高斯奖励分支定界已有先例。T8 使用冻结目标图中各向异性叶的 DIRECT7 可达集合，目标和条件域不同。 [原文](https://arxiv.org/pdf/1603.00150) |
| Aoki 等，3D-BBS，arXiv:2310.10023，§III-C/D、式 12–15、§IV | 重力初对准后全局六维假设，角度和平移层次分支 | 稀疏占据哈希多层上界，原文明确角度分支引入小比例低估，GPU 批量 | 重力辅助减初始姿态搜索 | 多分辨率六维快速搜索不是新贡献。T8 需单独验证角度域保证，不引用 3D-BBS 的经验角度界作为认证。 [原文](https://arxiv.org/html/2310.10023) |
| Koide 等，ICRA 2024，§III-B、§IV 式 9，重力初始化 | IMU 和相对 GICP 的短滑窗估计重力，随后 3/4-DoF 全局匹配 | 依地图约束与滑窗，让相对配准和 IMU 在退化处继续约束 | IMU 影响可观察自由度和跨时刻一致性 | IMU 降维、传感器先验辅助候选已有成熟机制。T8 用固定同帧 UKF，不引入滑窗重定位。 [原文](https://staff.aist.go.jp/k.koide/assets/pdf/icra2024_02.pdf) |
| Aoki 等，ROBOMECH 2023，*Localization Uncertainty Estimation Considering Calculation Time for NDT Scan Matching*，2P1-F25 | 从 NDT 收敛过程定位误差可能扩展的区域，选择额外多次搜索估计不确定性 | 对低误差风险区域减少多搜索 | 区域风险选择启动 | 与“只在风险上升时启动多候选”的宽泛想法直接重合。T8 用实测恢复护栏验证，事件触发单独不是创新。 [原文条目及 DOI](https://doi.org/10.1299/jsmermd.2023.2P1-F25) |
| LP-LIL，arXiv:2611.41363v1，§III 地图可用性、§IV-B/C 式 10 | 走航出图与回图恢复，重力约束地标对生成四维假设，按空间盆地去重复 | 粗占据→稀疏距离场→有界 4DoF→多分辨率 GICP 验证接受 | IMU 参与先验、子地图和状态交接，重叠／可观测性触发 | 其组合与用户提出的高层恢复框架高度重合，不能把低维、分层和事件的组合当原创。T8 提议的是弱轴条件强剖面和原生 NDT 奖励上界，单帧而无地标索引。 [预印本原文](https://arxiv.org/pdf/2611.41363) |

多假设还常采用粒子表征，成熟 MCL 通过观测似然更新并保留多个状态。T8 候选库只是单帧恢复的工作集合，不能宣称维护多峰时序后验。无约束全空间搜索或从离线 GT 导出候选都不在本研究之内。 [Koide 等原文 §II-A 的 MCL 比较](https://staff.aist.go.jp/k.koide/assets/pdf/icra2024_02.pdf#page=2)
