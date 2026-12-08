# 单行复跑

启动依赖和冻结资产见 ROS1_REPLAY.md。下列命令按已执行的串行顺序运行，避免 J 与 J_fast 同时争用内核。

```bash
cd /home/jian/m7_lean_ws && python3 docs/m7_lean/build_fast.py
cd /home/jian/m7_lean_ws && M7_AUDIT=1 bash docs/m7_lean/run.sh J j_early 200 && M7_AUDIT=1 bash docs/m7_lean/run.sh J_fast fast_early 200 && M7_AUDIT=1 M4_LATE_FORK=2524 bash docs/m7_lean/run.sh J_fast fast_late 2624 && M7_AUDIT=1 M4_LATE_FORK=2524 bash docs/m7_lean/run.sh J j_late 2624 && M7_AUDIT=1 bash docs/m7_lean/run.sh J j_normal normal && M7_AUDIT=1 bash docs/m7_lean/run.sh J_fast fast_normal normal
cd /home/jian/m7_lean_ws && python3 docs/m7_lean/evaluate.py "$PWD"
cd /home/jian/m7_lean_ws && bash docs/m7_lean/run.sh J full 0 && bash docs/m7_lean/replay_ros.sh J
cd /home/jian/m7_lean_ws && bash docs/m7_lean/run.sh J cold_j 1 && bash docs/m7_lean/run.sh J_fast cold_fast 1 && python3 docs/m7_lean/evaluate.py "$PWD" && python3 docs/m7_lean/analyze_ros.py "$PWD"
```

最初只读 profiling 使用冻结 M4 前端可执行文件。实际配对计时使用同一个 M7 二进制、相同设备和线程，J_fast 只多加载一个导数符号。冷启动含地图读取、索引建立、录包定位和处理首扫描；每次重启进程，未清空系统页缓存。
