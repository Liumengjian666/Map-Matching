# M4-R7 复核

在含历史冻结缓存的独立工作树操作。依赖 R6 的 causal.cpp、eval.py，既有 M8 评价库与编译脚本、ROS Noetic、PCL、Eigen、Python NumPy/pandas/SciPy/matplotlib、同一外盘及所有 R6 C 的逐帧 trajectory.csv 与 layers.csv。仓库未上传数据集。输入路径见 sample.py 与 R6 eval.py，编译依赖见 build.sh。仅归档复核直接运行 plots.py，无需重配准。

以下用于全新空运行目录的复现，本次已完成的调用不得在本轮重做。

```bash
cd /home/jian/m4_r7_ws/docs/m4_r7 && python3 sample.py
cd /home/jian/m4_r7_ws/docs/m4_r7 && bash build.sh
cd /home/jian/m4_r7_ws/docs/m4_r7 && bash run.sh
cd /home/jian/m4_r7_ws/docs/m4_r7 && python3 evaluate.py
cd /home/jian/m4_r7_ws/docs/m4_r7 && python3 plots.py
```

sample.py 将离线标签独立存入 offline.csv，C++ 只读取 .in 中的目标路径、帧号、源云路径和粗层矩阵。按原 0.1 m VoxelGrid 取点，保持顺序。run.sh 拒绝覆盖已存在输出。运行期间未并行开展其他实验。tc、tf 以 c00…c33、f00…f33 行优先存放。G 为 m²，step 为平移差 m，p1/p05 为原 D 两层探针命中数，probe_ms 独立于 fine_ms。D 只在 C 的粗终点重算，不重新运行 D 轨迹。block=0 表全段抽样，1–4 为四个时间块，late 在尾段内重新分块。峰值为每个范围的进程 RSS，尾段与 Boreas 共用同一进程。单次串行重放只解释固定状态增量耗时，不能外推实时性能。

首次构建截取旧入口前半段时未闭合 P64_DIRECTIONAL_TOOL 预处理块。补齐 #endif 后才编译成功。该次工程修正发生于首次实验之前，未改变算法或重跑扫描。

不依赖 PCD 的结果复核，使用 records 中原生输出、time 记录与离线标签。运行目录为本文件所在目录。

```bash
cd /home/jian/m4_r7_ws/docs/m4_r7 && python3 evaluate.py --archive && python3 plots.py
```

归档复算得到三个主 CSV 与初次输出逐字节相同。records/offline.csv 的缺配对行仅用于保存原始离线最近位置与 valid 标志，正式终值表已经置空无效参考。结果中的 strict 统计不同扫描的合法配对数，不重复统计末帧。
