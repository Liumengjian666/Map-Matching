# R8 重现

使用 b163eb8d 所在实验谱系和已有 R6/R7 本机缓存。相同主机 GNU C++17、Eigen、PCL、ROS Noetic、原 M8 tracker.o、八线程 OpenMP，未改原工程。只在全新独立工作树运行，suite.sh 不覆盖输出。执行位置固定为 docs/m4_r8。prepare.py 取历史 R7 选择清单，并读取原 .in 记录，含源路径及冻结种子，无在线参考。R6 runner 保留历史依赖，不能在缺少资产的空机直接执行。

```bash
cd /home/jian/m4_r8_ws/docs/m4_r8 && bash build.sh
cd /home/jian/m4_r8_ws/docs/m4_r8 && python3 prepare.py
cd /home/jian/m4_r8_ws/docs/m4_r8 && bash suite.sh fixed && bash suite.sh smoke && python3 gate.py
cd /home/jian/m4_r8_ws/docs/m4_r8 && bash suite.sh full
cd /home/jian/m4_r8_ws/docs/m4_r8 && python3 analyze.py && python3 plots.py && python3 verdict.py
```

R6 causal.cpp 1–163、223–228、267–268、308–309、323–326 经 build.sh 抽取，拼接 entry.inc 和 loop.inc。原编译脚本链接 driver.o 和独立优化核 mix.o。mix.cpp 27 行构造统计，53 行建图，113 行累积，143 行并行归并，161 行 EM/GN，182 行数学检查。driver 生成源码的 206 行创建原跟踪器，220 行 IMU 传播，227–231 行终检和一次校正。每条运行独立初始化。固定帧不提交。固定与冒烟阶段的数学及更新断言见 gate.py。时间含真实动态重关联和终点检查。核心为帧内总时间减读取，进程吞吐含冷启动、建表与输出。H0/H1 采用相同日志，历史 C 为原运行器计时，不能据此消除跨批次系统负载、编译与日志开销差异。以相同终端运行 verdict.py 可直接从归档 CSV 复算门槛。地图图需本机建表输出。

轨迹矩阵按行主序字段标记，pred 为因果初值、ndt 为混合目标终值、state 为校正后状态。1秒相对平移在配对间隔±60 ms内比较对应起点局部系。严重事件按历史位置误差超过0.5 m且连续至少1 s，间隔超过200 ms或中断则分段。Boreas 同时标、走廊±5 ms、OMNI 原配对、Slippage 双侧20 ms内插值并转换到原约定原点。无逐算法后验对齐。事件数量为数值初筛，另按实际时段核查。

完成 analyze.py 后还应运行以下归档核查。固定帧没有滤波更新，receipts.py 以原 R7 帧号回填时标并移除固定帧占位计时列，附加尾段和短窗凭证。validate.cpp 单独验证固定概率表达在单位与坐标变换下的一致性，以及跨父格、邻域消失、离群底的全源求和。它不执行额外实际扫描。

```bash
cd /home/jian/m4_r8_ws/docs/m4_r8 && python3 receipts.py
cd /home/jian/m4_r8_ws/docs/m4_r8 && g++ -std=c++17 -O2 -fopenmp -I/usr/include/eigen3 validate.cpp -o ../../run/validate && ../../run/validate
```

构建记录按运行器实测，H1 写出地图分布 CSV 的开销也进入建图与整进程时间。stats 的 index_bytes 仅统计常驻两个向量容量，RSS 独立取 /usr/bin/time。轨迹 total_ms 在扫描读入前开始，到校正后停止，输出写盘另计入整进程。核心含源云预处理、IMU、配准及校正，match_ms 只含 align8。原生参考臂来自 R6 的 FULL_LOCALIZATION_RESULTS.csv。CSV 中比例按0至1，COMPARISONS 中为 H1/基线−1。实际核心曾出现明显长尾，不能用中位数替代最坏延迟。
