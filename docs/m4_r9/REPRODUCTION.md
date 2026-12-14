# 复算与本机重现

离线复核 Git 归档中的完整指标和判定可在本目录执行 python3 verdict9.py。完整实验依赖原有冻结资产与 Noetic 工作环境，路径见 suite.sh、qualify.py 和 [R8](../m4_r8/REPRODUCTION.md)。仅在新的独立工作树、空 run 目录执行下列单行命令。不要覆盖历史结果。

```bash
cd /home/jian/m4_r9_ws/docs/m4_r9 && bash build.sh && cmp mix9.cpp ../../run/build/mix9.cpp && python3 ../m4_r8/prepare.py
cd /home/jian/m4_r9_ws/docs/m4_r9 && bash suite.sh legacy && bash suite.sh fixed && bash suite.sh smoke && python3 qualify.py
cd /home/jian/m4_r9_ws/docs/m4_r9 && bash suite.sh full
cd /home/jian/m4_r9_ws/docs/m4_r9 && python3 spectra9.py && python3 analyze9.py && python3 verdict9.py
```

build.sh 沿用 R8 driver.o、bridge.h 和链接命令，重新编译匹配核。patch.py 从 Git 归档的 R8 源码生成 mix9.cpp。运行目录 H0、H1 是旧驱动接口名，full、fixed、smoke 的归档标签为 H0c、H1c。仅 legacy 启用旧协方差。R8 首帧复核只在每张地图每个拓扑执行一次。其余旧种子仅计算信息。正文中旧终值均来自 R8。TOPOLOGY 的摘要对象为按原遍历顺序连接的 int32 父索引三元组、子编号、点数和 float64 三维均值。另核验旧网格与 R6 PCD 哈希。

源点并行归并沿用显式8线程，默认 OMP 和 OpenBLAS 均设1。计时用单进程串行，core_ms=total_ms−load_ms，单帧 total 含读取，进程吞吐还含冷启动和写出。时间单位 ms，RSS 用 KiB。固定帧附加导出在 match_ms 外，未放入连续计时。地图构建含旧资格与第二遍计算。历史时间跨批次、实现与编译配置。

analyze9.py 调用已冻结的 R8 分析和 R6 参考关联逻辑。FRAMEWISE 的 state 是后验，ndt 是匹配输出，pred 是先验。events.csv 为相对秒。固定帧用有效参考标志 valid，空误差不得填零。MAP_COVARIANCE_RECEIPT 的叶权为1，点权为 N，统计量为加权经验分位数。lambda 按升序，sigma 为升谱后标准差，det_ratio 为新旧之比，Q_diff 为差矩阵的 Frobenius 范数，peak_ratio 为同中心峰值之比。图 scale.png 展示叶经验分布，零谱与低于横轴范围的值见表。FACTORIAL 的 delta 是 test−base，pct 为相对百分比，零分母留空。
