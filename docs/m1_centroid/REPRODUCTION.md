# 第102节原机复核

独立树 /home/jian/m1_centroid_ws，research/m1-centroid。规划56a427ea1，起点e569cf837，预注册2fd8951ea，算法376ecc8a1。原机依赖见[第87节复现](../m7_radix/REPRODUCTION.md)，保留 m7_radix_ws/run/build、full 与 m4_deskew_ws/run 的扫描、PCD、时标、标定、初值和惯性数据，依赖原 ROS Noetic、PCL、Eigen 与编译脚本。只在空工作树复建，严禁覆盖运行目录。以下每行独立执行。

    cd /home/jian/m1_centroid_ws/docs/m1_centroid
    sha256sum -c ARCHIVE.sha256
    bash build.sh
    g++ -O3 -std=c++17 -I../../run/build unit.cpp -o ../../run/build/unit
    ../../run/build/unit
    python3 -Bu run.py fixed smoke >../../run/check.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py

单个定位进程，OMP_NUM_THREADS=1，内核显式8线程，顺序7东、西，19东、西，31东、西。固定和冒烟用全量检查，完整运行不重复补偿全点。全程核对原时标、点数、初始状态、前20帧位置姿态、命中和接收决定。已存在的运行输出只读校验。原始时钟不可逐字节复现。历史对照不同运行批次，原运行器相同底座，时长为实测筛查。

archive 中 csv.gz 为各帧轨迹、误差与运行数据，front.gz 为压缩的 desk.csv，matrices.gz 为帧号及预测、匹配、后验三个行优先4×4矩阵。RECEIPTS.tar.gz 收纳逐组日志、时间、固定与短窗文件。若存有 .part00 等二进制分片，仅在全新导出目录对分片执行下面一行。

    for p in archive/*.part00; do test -f "$p" || continue; f=${p%.part00}; cat "$f".part* > "$f"; gzip -t "$f"; done

数据合同为Boreas Road Trip东14-28建图14-38定位、西14-44建图14-34定位。同日不同趟，已知初姿，使用原融合参考，已接触。参考只离线评分，未逐算法对齐。相对运动取1秒且时差容限60毫秒。三维超0.5米持续至少1秒，间隔大于0.2秒截断。保留惯性间隙及全部困难时刻，拒收与超差分列。西洞209帧仅解释。

归因表由完整归档离线生成，不进入匹配或验收。

    python3 -B attribution.py
