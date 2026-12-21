# 成熟依据及前例
复用第70、77节及M2-R2已获取全文和版本，本轮复核原文相关公式、源文件路径和实际投影位置。没有新增作者全程复现。论文分区未重新核实，不以预印本或会议代替中科院分区。
- Turcan Tuna 等，[X-ICP](https://arxiv.org/abs/2211.16335)，IEEE T-RO 2024。局部对应按法向与力臂对主方向贡献分级，以约束优化处理可定位性，讨论了解后投影的局限。后续同作者[代码](https://github.com/leggedrobotics/perfectlyconstrained/blob/0fbe4175ea205a271f85287abfd8048e5f7dd32a/libpointmatcher/pointmatcher/ICP.cpp#L2071) 2071及2550起，仓顶MIT、子库按自身许可。这里限制观测行的附加部分，未投影最终解。
- [DCReg](https://doi.org/10.1177/02783649261465040)，IJRR 2026，式18–20及[DetectDegeneracy](https://github.com/JokerJohn/DCReg/blob/8ce8451b15491a4bbe17cf85ab02a8bed6696861/DCReg/include/dcreg.hpp#L198)，198–250，冻结版本未见许可，仅借鉴旋转消元，未移植预条件器。项目实际使用M2-R2的伪逆和不可信方向处理。
- Pfreundschuh等，[BIEVR-LIO](https://arxiv.org/abs/2604.14421v2) 附录C式14–17。[作者实现](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/src/ls_optimizer.cpp#L55)，BSD 3-Clause。第77节已核实原始像素、最近体素回退、权重和关闭导数清零。沿用作者ID与局部优化，不运行在线建图后端。
- LP-ICP 2025 [预印本](https://arxiv.org/abs/2501.02580) 式9–12已有方向贡献投影。项目第71节是源点换层，K是滤波观测降维。当前限制图像导数的耦合子空间，不换点或改滤波。检索与已有资料足以排除把投影本身当作创新，不足以主张首创或无等价先例。
