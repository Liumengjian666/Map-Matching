# 再现实验

独立工作区以 `cd03a2a47d15b2411d281471128bdec4fc15d940` 为实验父版本。原作者 Git 对象和原作者库为 `ccb78282786c3e191e7bb8a8069f751b42ef759e`。本地依赖路径固定在 [构建脚本](build.sh) 和 [回放脚本](replay.sh)。运行环境为既有 ROS Noetic、Eigen、TBB、PCL 1.10、Ceres、继承的 UKF/ROS 适配运行器。C++ 诊断求解器与冻结作者库均以 O3 编译，回放与 Eigen 方向分析入口沿用 O1。OpenMP 环境与 TBB 线程上限均为 8。

```bash
cd /home/jian/m2_native_ws && bash docs/m2_r2_native/build.sh
```

```bash
cd /home/jian/m2_native_ws && bash docs/m2_r2_native/replay.sh
```

```bash
cd /home/jian/m2_native_ws && bash docs/m2_r2_native/replay.sh audit
```

```bash
cd /home/jian/m2_native_ws && python3 docs/m2_r2_native/evaluate.py
```

第 2 条依次执行 Shield1、IILABS，各作三次 OFF/ON 配对。仅 ON 在目标窗启用同一匹配求解器的诊断。Shield1 第 2523 帧只提供合法前序方向资格，随后记录完整 100 帧尾窗。IILABS 使用 DIFF 独立冻结高度图与已有 OMNI 三窗，OFF 实际运行 F-ID。第 3 条单独审计六帧，表面支撑、真实终点 H 复算和参考样本均在离线记录，计时与正式核心比较分开。

`run/{1,2,3}/{off,on}/{shield,iilabs}` 保存新轨迹、逐帧计时和 `/usr/bin/time -v` 进程资源原始日志。归档 [linearizations](linearizations) 保存首轮 ON 的 977 帧全部含导数线性化。时间戳整型纳秒，双精度 H、b 采用可回读十进制。CSV `phase` 的 `first/last` 为在线首末姿态，`endpoint` 等为独立离线诊断姿态。两种记录的 `effective` 是同一真实有效像素定义。

本轮没有下载、重新建图、重跑原作者里程计或改变滤波。计时受 TBB 调度与主机波动影响，所有顺序及每配对验收均保留。
