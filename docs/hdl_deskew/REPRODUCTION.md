# 第99节复现

2026-12-26，research/hdl-deskew，工作树 /home/jian/hdl_deskew_ws，计划5fe847026，起点c530a2c5e，预注册7e1256f02，执行e6bc0fd75。需原研究机Ubuntu/Noetic、PCL 1.10及[已有库、原始点云、点时与参考](../hdl_rt/REPRODUCTION.md)。使用原第92节运行输出及第63–64节原机历史路径。Boreas Road Trip 2024-12-04同日不同趟，东14-28建图14-38定位，西14-44建图14-34定位，已接触，非盲测。首姿已知，参考与惯性相关。禁止在线读取参考及从历史位姿恢复。

在独立新工作树 docs/hdl_deskew 中按顺序运行。现有目录只核对，不能覆盖。INPUT.sha256 包括本机可执行文件，因此编译器和依赖须匹配。正式运行必须串行，不并行下载或运行其他实验。原机每次匹配显式8线程，原H0c显式8，线性代数库环境1。库实现与运行批次不同，仅作系统成本筛查。

    sha256sum -c ARCHIVE.sha256
    bash build.sh
    sha256sum -c INPUT.sha256
    python3 -Bu run.py fixed smoke >../../run/check.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py

archive 下 HDLc.csv.gz 为完整时标轨迹，motion.csv.gz 为各扫描校正前的状态和补偿记录。原HDL、H0c、A完整误差与轨迹在 ../hdl_rt/archive。离线评分用既有本机历史原始输出并逐帧对照旧归档。固定帧与冒烟日志另存。仅离线对照，不含ROS1消息链或Orin实机。
    python3 -B compare.py
