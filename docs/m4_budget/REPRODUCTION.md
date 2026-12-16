# 复现与证据
独立工作树 /home/jian/m4_budget_ws，research/m4-rt-budget。起点4bd5c30e6，GitHub预注册e0c4ccfe6，执行e3bda53b3，日志检查修复dc53d3039，数据b60552784。本机53d1ccc95、90cc39f27、3606ef21c、ce9c6c152，上传按树核验。

## 成熟依据与边界
[Gelfand等 3DIM 2003](https://www-graphics.stanford.edu/papers/stabicp/stabicp.pdf) 原文步骤A1–B3按点面约束投影贡献排序，从当前约束最小的方向选点。未复现作者代码，源码许可未核。继承[RMS的原始采样核](https://github.com/ctu-mrs/RMS/tree/d9a01440ff27f16dbd246819014b70e9ebfd2538)和[三库历史实验](https://github.com/Liumengjian666/Map-Matching/blob/45b1835faeb004f5b09a622e2270be335bc5097e/docs/m8_full/r3_sampling_comparison/SAMPLING_PROTOCOL.md)的对照经验。Petracek等[RA-L 2024算法1](https://arxiv.org/pdf/2312.07337)使用邻域方向幅值直方图均衡，MIT， computeGFH、sampleByGFH。BIEVR-LIO作者[源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e) BSD-3-Clause，[论文](https://arxiv.org/html/2604.14421v2)式9及preprocess.cpp第28–168行sampleInformed在地图起伏区域保留高密度点，其他区域保粗点。本轮仅复用历史核查，未重跑这些作者算法，不宣称优于它们。方向条件和稀疏预算结合仍须实测。

## 调用链
复用第63节driver.o、完全相同去畸变输入及UKF。build.sh核对历史核与对象。generate.py从第61节kernel.cpp精确替换align8至solve间的源点传递。预测姿态下按原地图索引保存质心父格号，原方向验证、两侧对比和激活父子替换不变。H无选区，G选区但均匀，P与S在实际激活的细区域优先。budget.hpp按种子、帧号、质心号生成互异64位排列值，先得第K+1个哈希作为均匀截点。优先集合小于K时从余点取最低K−|优先|个，超额只在优先集合截断，原序压紧XYZ传入solve。相同状态均匀集合外的入选点数即added。配准器仅读XYZ，原求解器终检以实际保留点完成，外层原有全池输出转换成本仍计入。每帧留存id_hash，可用原输入和脚本重建。约线性期望时间，临时空间线性。RMS等不充当新臂。

execute.py校验共同16维状态、协方差、时间、全池点数、实际预算、未知方向回退、实际更新、P/G首次换点前轨迹及首个不同点集帧的预测和运动输入。test.cpp用全排序核对210组。东31首次换点帧999的OpenMP并行归约诊断均值为0.43955202797463111与0.43955202797463105米。唯一工程修复将该输出比较放宽到8倍双精度机器精度相对容差。其余运动字段仍严格相同。无匹配改动，无重编译。保留首次失败日志，复用已完成23条，仅执行剩余西P31。第62节评价函数复用，归档points为实际匹配点数，source为全池。严重事件>0.5米持续≥1秒，间隙>0.2秒切断。两完整参考来源、许可、时标与掉样见[第62节](../m4_rt/REPRODUCTION.md)及[第63节](../m4_deskew/REPRODUCTION.md)。脚本不读取在线参考。

## 空副本执行
使用已有第61和63节编译资产及数据，8线程混合核。以下命令每行单独执行，勿覆盖历史目录。已有结果目录自动核验，不启动重复实验。
 
    cd /home/jian/m4_budget_ws/docs/m4_budget
    mkdir -p ../../run/build
    ln -s /home/jian/m4_deskew_ws/run/{east,west,14-34,14-38} ../../run/
    bash build.sh >../../run/build.log 2>&1
    OPENBLAS_NUM_THREADS=1 python3 -Bu execute.py >../../run/serial.log 2>&1
    OPENBLAS_NUM_THREADS=1 python3 -Bu execute.py >../../run/resume.log 2>&1
    python3 -B score.py >../../run/score.log 2>&1
    bash pack.sh

若用修复后源码从空目录执行，第二次execute仅回读。原始运行日志、时间与状态在archive/receipts.tar.gz，东/西各三张图及24条压缩轨迹分开保存。
