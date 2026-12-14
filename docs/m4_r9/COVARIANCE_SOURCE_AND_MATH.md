# 协方差的来源与本轮控制变量

## 三种统计合同

* 实装 [NDT-OMP](https://github.com/koide3/ndt_omp/tree/5495fd9214945afcb4b35d5a1da385e405c52bf9) 源于该 SHA，BSD-2-Clause，PCL 派生文件另有 BSD 条款。本机 gate2_051_runtime/src/ndt_omp/include/pclomp/voxel_grid_covariance_omp.h 第107、211行初始化单位阵和比例，voxel_grid_covariance_omp_impl.hpp 第177、237、329–361行累积、中心化与谱处理。将初始 I 加入 Σppᵀ 再按旧实现化简，得到 (N−1)/N·(C+I/N)。R8 在谱域继承该约定。在 Magnusson 2009 的[三维 NDT](https://oru.diva-portal.org/smash/record.jsf?pid=diva2:276162) 第6章及[实装式6.8–13映射](../m4_r7/E_MATH_AND_SOURCE.md)里，指数评分与本项目截断混合密度的归一化方式不同。这里检验迁移适用性，未判定历史实现错误。
* [PCL 实现快照](https://github.com/PointCloudLibrary/pcl/blob/24cd10c256f381353e0aa9cd4a7732f3379348ad/filters/include/pcl/filters/impl/voxel_grid_covariance.hpp#L340) 以中心散布除以 N−1。该比较用于区分版本，实验未替换 PCL。
* 对硬归属高斯，固定均值后负对数似然中与协方差有关的部分为 N/2·[log det Σ + tr(Σ⁻¹C)]。对精度矩阵求导，正定内点满足 Σ=C=Σᵢ(pᵢ−μ)(pᵢ−μ)ᵀ/N。软归属对应责任加权均值和散布除以责任总和。本轮固定建图硬归属，在线 EM 不更新地图。奇异时不存在上述正定内点，沿用升谱约束。0.5 m 格内单坐标总体方差≤0.5²/4，N=6 时旧各向同性项 5/36 m²，对应 0.372678 m。这一上界只针对坐标分量。

## 实装

[源文件](mix9.cpp) 第25–40、104–122行仍由原始矩与原 Stat::init 确定均值、资格、κ 与父子互斥。第二遍逐点减同一均值。55–75行对中心散布除 N 后分解，dᵢ=max(λᵢ,0.01λ₃)，Q=U diag(1/dᵢ)Uᵀ。最大谱非正或明显负谱直接中止。单轴零谱由原谱地板处理。相对地板不能保证绝对噪声宽度。138、148–186行使用

    a_l = 0.45 V N_l / [N_legal (2π)^(3/2) sqrt(Πdᵢ)] · exp(−eᵀQe/2)
    Z = 0.55 + Σ_l a_l
    γ_l = a_l/Z, γ_out = 0.55/Z, E = −Σ_source log Z
    g = Σ γ_l JᵀQe, H = Σ γ_l JᵀQJ, J = [I, −[Rp]×/5]

H 为固定责任近似。有限父邻域截断令 E 为工程代理。220–245行保留35次上限、谱截断、0.25 m 和2°保护、动态试探与250点支撑。支持数检查均值距离≤√3倍格长，和责任大小是两种统计。diagnose9 在固定帧计时结束后检查原种子，记录源点平均责任、完整梯度及矩阵。连续运行关闭。247行起执行数学检查。旧分支只作固定种子复核。地图散布与在线源点责任的分母不同。

## 原文核对与归因边界

* [Ulaş 与 Temeltaş，Sensors 2023](https://www.mdpi.com/1424-8220/23/5/2671)，DOI 10.3390/s23052671，式1、2为均值与除 N 中心散布。其按层匹配再融合估计，文中链接的 [KIT-ISAS](https://github.com/KIT-ISAS/data-fusion/blob/master/algorithms/covariance_intersection.py) 是协方差交叉融合参考。未核验完整作者仓库版本及许可。
* [Sensors 2026，LGM](https://www.mdpi.com/1424-8220/26/19/6249)，DOI 10.3390/s26196249。第3节联合几何、结构与表面损失，结构项含重叠、相似性与紧凑性，投影协方差对尺度和旋转可导。§3.5 使用均值梯度范数和几何支持决定分裂、克隆、合并、剪枝及补建。§4.2.4 表3在 KITTI-360 00 的默认 LGM 为562.9 kB、平移误差0.1091 m、30.71 ms，0.5 m NDT 为5615.8 kB、0.1177 m、37.72 ms。表5仅几何项0.3757 m，加入结构项0.1103 m，三项0.1091 m。表6关闭自适应控制为0.4715 m，分量数同时由14065降至1657。该消融改变容量，不能证明单个统计公式的效果。论文 CC BY，数据声明称生成地图与配置须申请，未核实作者公开代码、SHA 或软件许可。本轮未复现该训练流程。
* [HGMR §4.1–4.2 与源码核查](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md) 提供 κ 和责任加权马氏距离先例。[Smoothed NDT](https://elib.dlr.de/196292/1/smoothed_ndt.pdf) 式6–7跨格混合一二阶矩，详见 [R7](../m4_r7/E_MATH_AND_SOURCE.md)。本轮不跨格平滑。总体协方差、谱地板和层级适配均不主张原创。
