# 复现顺序

本机独立研究副本 /home/jian/m6_held_ws，research/m6-heldout。复跑用全新研究副本，保留旧输出。本机路径、编译器、ROS Noetic、冻结第三方对象、数据与历史父目录依赖按 ../m6_seed/REPRODUCTION.md、../m6_rt_seed/REPRODUCTION.md 和第64节还原。需要历史 corridor、deskew、m4_rt、m6_seed、m6_rt_seed 的 run 目录，包括同输入完整状态和侧文件。缺失则停止。命令各一行，从新副本根目录执行。

    cd docs/m6_held
    bash driver.sh
    bash compile.sh
    OMP_NUM_THREADS=1 bash test.sh
    bash corridor.sh
    OPENBLAS_NUM_THREADS=1 python3 -B score.py
    bash tunnel.sh
    OPENBLAS_NUM_THREADS=1 python3 -B score_rt.py
    OPENBLAS_NUM_THREADS=1 python3 -B plot.py

tunnel.sh 只在 corridor.json 通过后执行。走廊输入sha清单、prefix、历史驱动与查表源码先核对，运行时分别 cmp 同偏差 G0 状态，参考只进入评价。双洞运行前检查合同哈希、冻结地图、IMU、扫描和起点文件，以原点时侧文件逐帧核对计数、时标与时间范围。原数据没有逐个重新计算完整哈希。每方向20帧冒烟，独立从原初值起跑全程，前缀一致。原有显式并行保持，进程串行，禁止同期计时任务。PEAK_SEED 环境变量存在即开启，关闭请 unset，不能设为0。关闭时不构建验证地图。

score.py 仅复用第75节评分函数和统计片段。初次汇总时循环同名局部变量覆盖首帧表，改为 initial 后仅读既有输出。双洞 score_rt.py 沿用第64节评价，读取同名历史 A。三维误差>0.5米连续至少1秒，间隔>0.2秒截断，新增时段按与历史事件无重叠判断，另报完整起止。1秒相对平移误差容差60毫秒。总时含扫描加载，核心减加载，进程吞吐另含初始化。RT_ 文件对应双洞，未加前缀的 EXPERIMENT_RESULTS、RUNTIME_RESULTS、TRAJECTORIES、RECEIPTS 对应走廊。结果目录 archive 内含双洞完整时序。plot.py 离线从峰编号还原提议水平位移，保留预测朝向和高度，检查相对同帧预测的位置误差变化，未运行另一条滤波分支。
