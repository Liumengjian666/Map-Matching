# 2026-12-26 第98节复现

research/m4-continuous-chart，工作树 /home/jian/m4_cont_ws，规划59a3162e2，起点0878a1f33，预注册48b1e0970，实施85ea2cf24。依赖[前版输入和对象](../m4_chart/REPRODUCTION.md)，m4_rt_ws/run 的原始测次、m3_tangent_rt_ws/run 的图表快照、m4_deskew_ws/run 的原点云时标及补偿合同、m4_open_ws/run 的驱动，保留研究机软件和数据许可。独立复现应使用新工作树及空运行目录，现有输出按 run.py 复核而不重新执行。以下在 docs/m4_cont 执行。

    sha256sum -c ARCHIVE.sha256
    mkdir -p ../../run
    bash bind.sh >../../run/bind.log 2>&1
    bash build.sh >../../run/build.log 2>&1
    cmp kernel.cpp ../../run/build/kernel.cpp
    sha256sum -c BUILD.sha256
    python3 -Bu run.py fixed >../../run/test.log 2>&1
    python3 -Bu check.py >../../run/check.log
    python3 -Bu run.py smoke >>../../run/test.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py

8线程静态调度，四个正式进程顺序执行，其他并行默认1。固定、短窗及正式日志见 archive/*_logs.txt.gz，矩阵见 *_matrices.gz，逐帧轨迹含时间、输入数、预测、匹配、滤波、责任、事件、误差与成本。命令行沿用 H0c 驱动名，环境变量由 run.py 指定实际内核和去高度分支。core_ms 为 total_ms 扣 load_ms，实际循环耗时与进程吞吐分开。历史计时仅工程筛查。建图绑定未独立计时。完整运行后再离线评分，固定轴取自建图合同。原生事件在评分脚本固定，未参与位姿推算。启动首姿和融合参考限制沿用先前合同，无逐臂对齐。
