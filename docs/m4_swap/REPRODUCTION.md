# 同洞换测次复现
/home/jian/m4_swap_ws，research/m4-rt-reciprocal。规划78a725eb8，起点f012854c0。预注册、执行、数据本机d2dfce54b、eb9c5e9ba、d931b3a28，GitHub f1f713861、25363012d、75d83996e，核对文件树。实名数据源University of Toronto ASRL [Boreas Road Trip及许可、时标和数据接口](../m4_rt/REPRODUCTION.md)，[KISS-ICP运动学、公式及冻结编译版本](../m4_deskew/REPRODUCTION.md)，[方向筛选及联合求解](../m4_geo/MATH_AND_SOURCE.md)。本阶段只改清单和驱动接口，无新算法、文献复现或原创性主张。

在空独立副本 docs/m4_swap 下，使用第62节本地缓存与第63节原程序。需原依赖路径，足够磁盘。保留已有run，勿在原目录重跑。cache.py只链接旧缓存并下载两份必要DMU，合计补齐3933个激光文件18140844096字节。逐个尺寸和MD5核验。INPUT.sha256要求同版本输入。正式运行先在第一次传输期间完成adapt.sh，再接pipeline.sh等待下载，以下可顺序等价复现。网络中断时仅在上次已退出且仅报BLOCKED_TRANSFER时再次调用pipeline.sh。本次先48并发下载后32、16、8续传，剩140份，再次调用完成。计时全程无下载。

    mkdir -p ../../run/build
    python3 -Bu cache.py
    bash adapt.sh
    python3 -Bu ~/m8_full_ws/docs/m8_full/fetch_ranges.py ../../run --workers 48 >../../run/download.log 2>&1
    bash pipeline.sh >../../run/second.log 2>&1
    python3 summarize.py

adapt.sh输出脚本在run中。prepare_rt.py仅交换同洞测次并固定计数，times.py从同目录读取。execute.py去掉原走航输入的跨测次相等断言，launch.py仍检查本轮所有臂首预测和完整状态、扫描时标、点数、无选区前等价及冒烟前缀。保持原显式8线程与串行运行。原始格式解码离线，核心扣PCD读取，完整计时含读取、补偿、配准、滤波。离线评价evaluate_rt.py与evidence.py复用，INTERVALS空表补列名。summarize.py针对本次已观察到的零事件作归档断言，原始评价结果不被修改。archive下每臂压缩CSV含预测、匹配位置、后验、完整误差和时标，receipts.tar.gz内含地图收据、输入与点时摘要、原日志、时标及初始状态，serial.log为完成回执。参考仅离线及共同首姿，纵向为建图首末水平连线投影。
