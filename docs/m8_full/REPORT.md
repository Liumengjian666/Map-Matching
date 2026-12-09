# M8-R2：多数据集完整基线与数据闭环

本报告完成 Boreas 全段定位，并汇总已完成的 FusionPortable Corridor 与历史 IILABS Slippage 结果。算法与参数均冻结；本轮没有开发 M9，也没有修改 M0–M7。

## 结论

- Boreas 冬季独立建图 961 帧，春季定位 8,866 帧；冻结地图含 8,277,226 点、132,435,764 字节。原生 NDT 全段有效输出 8,866/8,866 帧，完整参考配对 8,866/8,866，但出现两次预注册严重误差事件。ATE RMSE 为 0.1520 m，1 s 位置 RPE RMSE 为 0.1612 m。基线完整，未达到采样实验准入条件。
- 冻结参数 GICP 全段也完成，但第 1118 帧起不再接受地图观测，之后主要是惯性传播；严重误差从 27.481 s 出现。其全段 ATE RMSE 为 1,189,685.995 m。这只说明本次冻结 GICP 参数及状态/地图门控下失败，不代表 GICP 算法的一般性能。
- FusionPortable Corridor 的 NDT 条件性地图相关 ATE RMSE 为 0.05236 m；冻结 GICP 在约 116.6 s 后失去有效更新。该参考与地图相关，不作为独立绝对真值。
- IILABS 是已曝光、已知动捕初值的条件性跟踪。三个数据集身份（Boreas、FusionPortable、IILABS）都有完整条件性运行资产，但只有两个是本轮完成的新公共全段；这不等于完成三个原定主数据集，也不是三库盲测。
- Boreas 的 M1/随机/体素/RMS 组按冻结流程未运行：原生 NDT 两次严重事件，故不得绕过门槛继续采样比较。跨数据集 M1 独立优势仍未成立；IILABS 同预算结果中随机、体素和 RMS 已形成强对照。
- 原定 Newer College Short 仍 BLOCKED：完整序列 15,301 个已知扫描时标中本地有 8,001 个，缺少跨越全段的 7,300 帧（10,732,000,530 字节）；不能拼接成连续实验。

## 全段定位结果

所有指标来自未裁剪的因果全段输出。Boreas 位置参考与算法输入共享 IMU/ENU 参考合同；FusionPortable 采用地图相关条件口径；IILABS 使用此前已建立的 OptiTrack 条件性初值协议。完整列见 [FULL_BASELINE_RESULTS.csv](FULL_BASELINE_RESULTS.csv)。

| 数据集 / 方法 | 扫描 / 参考配对 | ATE RMSE | ATE P95 / 最大 | 1 s 位置 RPE | 严重事件 | 地图更新 |
|---|---:|---:|---:|---:|---:|---:|
| Boreas NDT | 8866 / 8866 | 0.1520 m | 0.2707 / 0.6049 m | 0.1612 m | 2，首个 908.037 s，合计 10.889 s | 8866 |
| Boreas GICP* | 8866 / 8866 | 1,189,685.995 m | 2,512,416.356 / 2,797,616.743 m | 4,020.429 m | 1 段，首个 27.481 s，891.859 s | 1118 |
| FusionPortable NDT† | 5726 / 4404 | 0.05236 m | 0.08081 / 0.29308 m | 0.03432 m | 0 | 5726 |
| FusionPortable GICP† | 5726 / 4404 | 440,568.057 m | 951,750.809 / 1,074,503.151 m | 2515.695 m | 68 段，101.788 s | 1208 |
| IILABS NDT‡ | 910 / 910 | 0.03978 m | 0.05573 / 0.07051 m | 0.01263 m | 0 | 910 |
| IILABS GICP‡ | 910 / 910 | 0.03062 m | 0.04421 / 0.06133 m | 0.01253 m | 0 | 910 |

* Boreas GICP 使用冻结 PCL GICP：最大对应距离 1 m、最多 25 次迭代、变换阈值 0.001，并加入下面说明的精确“无对应可能”运行时守卫。配准目标、参数、候选准入及 UKF 均未改变。其巨大的全段误差是在失锁后继续递推的完整轨迹结果，必须与失锁前的可用定位区分。

† FusionPortable 参考为地图相关条件性评价，严格 5 ms 最近邻关联覆盖 4,404/5,726 帧（76.91%）；未配对扫描仍保留在算法输出中。

‡ IILABS 是此前已接触的走航及条件初值，不是盲测。

原生 NDT 在 Boreas 大部分路段保持较小误差，但末段有两次严重误差；FusionPortable 条件轨迹也稳定。当前数据不支持“原生 NDT 在所有长走廊都共同失效”。本次冻结 GICP 设置在两个困难公共序列中都存在严重失效，不能外推为 GICP 家族的普遍结论。完整轨迹图：[Boreas](Boreas_MAP_COVERAGE.png)、[FusionPortable](FusionPortable_MAP_COVERAGE.png)。

## GICP 无对应运行时守卫与等价性

未优化的 PCL GICP Boreas 尝试在第 1350 帧停止并原样保存。其首个未收敛帧为 1118，最后一次地图更新为 1117；之后无更新帧的逐帧耗时上升到数秒至数十秒。

本轮增加可选的保守 AABB 宽阶段：将当前源扫描包围盒按因果预测变换，并与固定目标地图 AABB 求最小欧氏距离下界。只有该下界严格大于 PCL 最大对应距离 1 m 时，才能证明不存在任何可接受点对；否则执行原 PCL GICP。每帧重新判断，不将失锁状态跨帧缓存。

验证结果：在原始未优化部分与守卫版重叠的 0–1350 帧中，收敛标志、匹配支撑、地图更新决定及预测/NDT/UKF 三组 4×4 位姿矩阵全部逐项一致；不一致项为 0，矩阵最大绝对差为 0。首个未收敛仍为 1118，最后更新仍为 1117。首次守卫拒绝发生于 1267 帧。1267–1350 帧处理耗时中位数从未优化版 19.340 s 降至守卫版 23.1 ms；最大值从 45.118 s 降至 1.575 s。数据记录在 [GICP_GUARD_EQUIVALENCE.csv](GICP_GUARD_EQUIVALENCE.csv)。这证明运行时跳过不会改变被测状态，不证明 GICP 定位正确；也不能把失锁后无配准工作产生的低中位耗时作为成功加速结果。

全段守卫版 GICP 的核心耗时中位数为 15.87 ms，但 P95 为 704.17 ms、最大 27.86 s；E2E P95 为 951.98 ms、最大 27.86 s，地图更新只有 1118/8866。该失锁轨迹不满足实时定位成功条件。独立数值等价单元检查也通过，源码与编译输入哈希见 [GICP_EXACT_AABB_GUARD.md](GICP_EXACT_AABB_GUARD.md) 和 [GICP_BUILD_SHA256.txt](GICP_BUILD_SHA256.txt)。

## 计算、采样与资源

| 数据集 / 方法 | 核心中位数 / P95 | E2E 中位数 / P95 / 最大 | 离线整段吞吐 | 峰值 RSS |
|---|---:|---:|---:|---:|
| Boreas NDT | 115.80 / 487.16 ms | 123.72 / 499.37 / 4468.20 ms | 0.302 Hz* | 1,560,796 KiB |
| Boreas GICP† | 15.87 / 704.17 ms | 22.68 / 951.98 / 27,860.92 ms | 3.801 Hz | 1,721,736 KiB |
| FusionPortable NDT | 45.03 / 107.88 ms | 53.90 / 124.39 / 1601.95 ms | 16.34 Hz | 168,220 KiB |
| FusionPortable GICP | 87.05 / 244.68 ms | 95.64 / 265.19 / 1938.97 ms | 7.78 Hz | 149,072 KiB |

* Boreas NDT 的离线墙钟包含 27,581.46 s 顺序等待资产，核心及活跃帧时延不含这段等待；0.302 Hz 不是算法吞吐率。Boreas 全程 E2E 与核心的高 P95/最大值仍表明不能宣称 10 Hz。Boreas 地图占 132.44 MB。

本次必须保留完整条件：减点率、精度、运行时按相同定位 runner 和线程报告。Boreas 没有运行减点组，不能据此推断大规模点云下 M1。IILABS 同 runner：M1 平均 5,437.5 点（较 10,875.6 减少 50.0%），ATE 相对全点 NDT +0.12%、1 s RPE +0.57%，核心中位数 28.11 ms、相对 M8A 的 42.33 ms 降低约 33.6%。然而随机同预算核心中位数约 21.78–23.04 ms，体素约 16.85 ms，RMS 约 29.26 ms且点数更少；因此 M1 尚未在等预算精度—效率对照中证明独立优势。细节见 [COMPARATIVE_RESULTS.csv](COMPARATIVE_RESULTS.csv) 与 [RUNTIME_RESULTS.csv](RUNTIME_RESULTS.csv)。

## 数据资格和门状态

- Boreas 完整冬图/春测、完整严格参考配对及 NDT/GICP 连续轨迹：**PASS（条件评价资产）**。两条走航的转向和动态去畸变限制以及位置参考共享 IMU 硬件的约束仍在 [MAP_GT_INIT_CONTRACT.md](MAP_GT_INIT_CONTRACT.md) 中披露。
- FusionPortable Corridor 全走廊 NDT/GICP：**PASS（地图相关条件评价）**。官方传感器原点/录制时钟尚不能升级为独立绝对真值。
- Newer College Short：**BLOCKED**。缺失分卷覆盖全走航；不拼接碎片。
- 三个原定主库（Boreas、FusionPortable、Newer College）均合格：**BLOCKED**。两个新公共完整走航加一个已接触 IILABS 条件数据，并不等同于三个原定主库或盲测泛化。
- Boreas 采样消融：**按冻结准入门槛 SKIPPED**。原生 NDT 全参考覆盖但有两次严重事件；脚本不会把失败轨迹当作采样正对照。
- M1 独立贡献：**现有条件数据 FAIL / 跨数据集 BLOCKED**。未达到与最强成熟同预算方法的预注册优势；本轮不重开 M1。
- 10 Hz 部署：**FAIL / 未证明**。离线全段完成不代表长时间在线实时运行。

完整资产清单见 [DATASET_MANIFEST.csv](DATASET_MANIFEST.csv)，坐标/初值/时序见 [MAP_GT_INIT_CONTRACT.md](MAP_GT_INIT_CONTRACT.md)，地图重叠和参考覆盖见 [COVERAGE_REPORT.md](COVERAGE_REPORT.md)，单行命令见 [REPRODUCTION.md](REPRODUCTION.md)，机器可读结果见 [results.json](results.json)。

完整参考配对轨迹（包含每扫描估计位姿、参考索引、APE、输入点数及更新次数）已压缩随报告交付：[Boreas NDT](trajectories/Boreas_A_trajectory.csv.gz)、[Boreas GICP](trajectories/Boreas_GICP_trajectory.csv.gz)、[FusionPortable NDT](trajectories/FusionPortable_A_trajectory.csv.gz)、[FusionPortable GICP](trajectories/FusionPortable_GICP_trajectory.csv.gz)。文件 SHA-256 见 [TRAJECTORY_SHA256.txt](TRAJECTORY_SHA256.txt)。

## 下一步

本轮无可批准的新算法结论。等待用户、科研总控与导师决定是否继续获取 Newer College 缺失分卷，或以 MulRan 作一次明确的资格替代。保持 M0–M7 冻结，不启动 M9，不修改稳定机器狗工程。
