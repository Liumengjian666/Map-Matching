# 复核和复现
本机独立工作树 /home/jian/m4_idt_ws，分支 research/m4-id-transfer。第64节的补偿后输入、前缀状态、冻结H0c对象与第77节的建图快照、历史固定状态驱动沿用研究机原路径。见[补偿](../m4_deskew/REPRODUCTION.md)和[高度图](../m3_tangent_rt/REPRODUCTION.md)。新空工作树保留同样外部依赖。按顺序执行，每行一条。

    cd /home/jian/m4_idt_ws/docs/m4_idt
    bash build.sh
    bash serial.sh >../../run/serial.log 2>&1
    python3 -B score.py
    python3 -B boundary.py

已有工作树略过构建。launch.py 复核已有输出，异常退出阻塞，不覆盖。正式运行前如需重新计时必须另建空工作树。日志见 RUN.log。两洞依次运行，Full、ID、Random串行，混合核内部8线程，TBB并行上限8，基础线程环境见config.sh。RECEIPTS.txt.gz内含time、日志、前缀和固定状态。archive的矩阵文件按帧记录预测、配准和后验，逐帧表含全部时标及误差。核心为total_ms减load_ms，保留运动补偿和输出变换。固定状态的random_ms夹有身份核验，只用连续时序统计计算成本。全点臂不载入属性，选点臂启动时从快照跳读高度图，仅保存键和均值，启动计入进程吞吐与峰值。选点预算与复制均在核心内。各臂计时一次，仅作同机阶段门槛判断。
