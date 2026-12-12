# 实验复现

在独立工作区运行。保留此前本机 M8、M1、T10–13 依赖及外盘挂载。继承 M8 的编译器、tracker.o、NDT-OMP 及 RMS 链接依赖，实际运行模式只有 T5_A 和 M1_METHOD=OFF。prepare.py 从原 M8 运行器生成独立源文件。suite.sh 跳过已成功退出的目录，中断目录需另存，不拼接轨迹。

```bash
bash /home/jian/m4_r6_ws/docs/m4_r6/build.sh
bash /home/jian/m4_r6_ws/docs/m4_r6/suite.sh B C A
python3 /home/jian/m4_r6_ws/docs/m4_r6/eval.py
```

按数据集逐臂串行。每个扫描的地图匹配起点来自原 IMU/UKF。M8 原文件 trajectory.csv 中 ndt 矩阵仍为第一级结果，C 通过 tracker.cpp 194 行的 decision_hook 引用传回细解，197–228 行使用修改后的 trans 校正。正式定位轨迹使用 state 矩阵。layers.csv 记录实际提交层、迭代和两终值平移差，未运行的层记 −1。核心为 total_s 减 load_ms，含终检，端到端为 M8 帧内总时长，整个进程吞吐包括地图与文件写出。地图 RSS 为建索引后的进程快照，含运行器其他对象。细尺度初始化复用 Matcher 构造函数后重新设置分辨率及目标，计入额外初始化。C 两实例仅共享目标点云。

Boreas B 初次执行在零基帧4696因236个支撑点被拒，UKF零更新，但旧日志分支未设置 PROPAGATE，运行器断言中止。本轮唯一工程修正为在新增拒绝分支同步状态字符串。中断记录独立保存，修正后从首帧开始，不参与正式评价。NDT-OMP 原始终止判断是 nr_iterations_ > max_iterations_，设置上限35/25不另改库内部计数，逐扫描如实保留实际计数。

D 的实际执行发生在 A/B/C 评价之后。复核完整归档时先检查冻结合同，已有输出无需重新运行。以下命令分别用于追加 D、汇总、读取冻结 PCD 头指定点数生成边界、独立核查归档。

```bash
bash /home/jian/m4_r6_ws/docs/m4_r6/suite.sh D
python3 /home/jian/m4_r6_ws/docs/m4_r6/eval.py
python3 /home/jian/m4_r6_ws/docs/m4_r6/footprint.py
python3 /home/jian/m4_r6_ws/docs/m4_r6/verify.py
```

verify.py 只依赖归档、Python、NumPy 及 pandas。完整重跑还依赖本机历史源码、冻结目标、查询缓存与标定，并非独立容器。causal.cpp 为实跑生成源码快照。build.sha256 相对工作区根目录。RPE 使用相隔 1 s ±60 ms 的有效参考对，各自在起始姿态下比较相对平移。位置与相对误差单位 m，事件时长 s。FULL 表 core_ms 为中位，delta_m 为两层均有有限终值的平移差均值。FRAMEWISE 表 state00 至 state33 为最终齐次矩阵，未配对的 ape 留空。时间戳 ns，帧编号从零开始。
