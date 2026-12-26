# 第97节复现

工作树 /home/jian/m4_chart_ws，分支 research/m4-chart-mixture。规划92ea588f3，基点381191b2c，远端预注册14e60f852，代码8439af737。继承[第89节运行器与输入](../m4_open/REPRODUCTION.md)、m4_deskew_ws/run、m4_rt_ws/run 的建图资产、m3_tangent_rt_ws/run 两份建图快照及原建图回波，需原研究机路径和许可。无下载。首个管道写入因不可寻址失败，保留 pipe_failure.log，唯一修复改用字节顺序写出，未改算法。新空运行目录下进入 docs/m4_chart，依次执行。已有输出会校验复用，禁止覆盖原归档。

    sha256sum -c ARCHIVE.sha256
    mkdir -p ../../run
    bash bind.sh >../../run/bind.log 2>&1
    bash build.sh >../../run/build.log 2>&1
    cmp kernel.cpp ../../run/build/kernel.cpp
    sha256sum -c BUILD.sha256
    python3 -Bu run.py fixed smoke >../../run/test.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py

四进程串行，求解器显式8线程静态调度，其他并行默认1。计时含首帧，不承诺跨批等价。输入合同见 raw.py 与 run.py。日志和矩阵见 archive 内的 *_logs.txt.gz 和 *_matrices.gz。地图预处理未独立计时。误差统计保留惯性间隙，1秒相对误差按最近60毫秒配对，无后验对齐。历史A及H0c来自 ../m4_open/archive。
