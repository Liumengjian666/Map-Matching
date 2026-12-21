# 本机复现
研究分支 research/m4-height-allocation，工作区 /home/jian/m4_ha_ws。使用独立空run的新副本。依赖第80节列出的本地只读工作区、M2-R2源、原第77节冻结建图产物和第64节补偿输入。保留历史依赖，不下载或重建数据。运行以下单行命令。

    cd docs/m4_ha
    bash build.sh
    source ../m3_tangent_rt/config.sh
    set -o pipefail
    python3 -Bu launch.py | tee RUN.log
    python3 -B score.py

build.sh核对原始对象并编译。固定六个状态用历史H0c矩阵独立复核，影子解不反馈。正式仅新跑Random和Direction，其他轨迹从历史档案读取。驱动名称H0c沿用桥接口，不代表实际概率后端。固定和正式进程各自独立初始化伪随机序列，固定帧不消耗正式预算。已有输出目录只读，重跑请用独立工作树。
参考以原首姿、地图原点及建图首末水平轴为准，逐帧精确时标。1秒相对量为各自起始局部系的位移差，时间容差60毫秒。严重为三维超过0.5米持续至少1秒，0.2秒断点。完整帧表含实际分配、更新和时标，矩阵见archive。核心含点时补偿、额外查询、资格、分配、优化、终点检查和滤波，扣扫描载入。alloc_ms已在匹配内，不另相加。进程时间含启动。速度仅离线。第77、80节成本是历史跨批。两个方向是同一Boreas数据集内部的条件评价。

    python3 -B exposure.py

exposure.py只读复核首次非零高度前与Plane逐帧位姿、点序摘要和更新一致，输出全程分配份额及配对图。

    python3 -B attribution.py

PARTITION.csv 按Direction实际资格拆解全程沿轴平方误差和。prefix是no的子集，不重复相加。仅用于事后解释。
