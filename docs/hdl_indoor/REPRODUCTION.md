# 第100节复现

2026-12-26，独立树 /home/jian/hdl_indoor_ws，分支 research/hdl-indoor。起点6d6868e25，规划0be88a252。保留原机第92节库、R6和R9的运行资产、R6的评价脚本依赖及原数据目录。仅在空运行目录执行，已有输出仅校验，不能覆盖失败或拼接轨迹。在 docs/hdl_indoor 每行独立执行。

    sha256sum -c ARCHIVE.sha256
    bash build.sh
    sha256sum -c INPUT.sha256
    python3 -Bu run.py fixed smoke >../../run/check.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py >score.log
    python3 -B plots.py

Ubuntu、ROS Noetic、PCL 1.10。沿用第92节编译选项，官方动态库为同一文件。CPU NDT 8线程静态配置，OPENBLAS_NUM_THREADS=1。正式五组串行，不与其他实验或下载重叠。历史A和H0c从原输出重评分，误差和时间须与旧摘要一致。计时只含定位进程。运行器不加载参考，不使用旧算法的位姿。独立参考数据许可和初始化限制沿用[原评估](../m4_r6/REPORT.md)。

FusionPortable Corridor采用Leica地图，原始点时与扫描时序限制保留。位置参考地图相关，严格5毫秒最近时间配对，未覆盖区段保留输出。IILABS按独立DIFF图、OMNI三窗口及Slippage，已接触的首姿条件评价。Slippage以既有变换和双侧时间约束插值，只用于评分。Boreas Road Trip为另一个输入合同，复用[第99节](../hdl_deskew/REPORT.md)双洞已补偿结果，单独展示。不混入跨季节Boreas。当前三库原始数据不再次发布。

归档将走廊逐帧表按字节分片。单独重画图时在新导出的归档目录先执行下行，再运行 plots.py。RECEIPTS.tar.gz 含固定、冒烟与正式日志及资源回执。

    for p in archive/FusionPortable_*.gz.part00; do f=${p%.part00}; cat "$f".part* > "$f"; gzip -t "$f"; done
