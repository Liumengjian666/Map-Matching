# 原机复核
工作树 /home/jian/m4_mass_ws，分支 research/m4-id-mass。继承[上一阶段](../m4_idt/REPRODUCTION.md)研究机依赖，另需 ~/m4_geo_ws/run/build/kernel.cpp 和 ~/m4_idt_ws/run/fixed/{east,west}_both/states。kernel.cpp 由 ../m4_geo/generate.py 生成，构建先校验摘要。build.sh 生成并编译核与adapter.cpp，使用同路径旧驱动对象。新空工作树依次执行。

    cd /home/jian/m4_mass_ws/docs/m4_mass
    mkdir -p ../../run
    bash build.sh
    bash serial.sh >../../run/serial.log 2>&1
    python3 -B score.py
    python3 -B boundary.py

已有输出只校验，禁止覆盖。H0c粗层，OpenMP 8线程、TBB上限8。核心含补偿、选点、系数、求解、终检和滤波，扣原扫描读取。其他组用 ../m4_idt/archive 逐帧存档，跨批计时。RECEIPTS.txt.gz 含状态与time，archive含实际轨迹及矩阵。ID、Full、Random各组的原始日志在上一阶段。固定帧Unit与Mass各一次，不推进实际滤波。
