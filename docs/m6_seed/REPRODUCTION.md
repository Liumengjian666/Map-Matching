# 第74节后续实验复现
主机科研工作树 /home/jian/m6_seed_ws，分支 research/m6-peak-seed。只在包含相同只读依赖的新副本执行，避免覆盖结果。需要原走廊工作树 /home/jian/m4_corridor_ws 的 run/build、prefix、H0c及H1c初态、历史轨迹、计分文件、冻结M8运行环境和驱动依赖。见[历史配置](../m4_corridor/REPRODUCTION.md)。旧数据集和编译对象不随报告重复上传。build.sh核对原对象和冻结输入，将原因果驱动偏移参数从整数改为单精度，保留原窗口和轴，重命名原求解器符号供包装器调用，未更换优化器。实际首次构建先执行build.sh中驱动编译段，后执行compile_seed.sh并在正式实验前重新链接一次。编译结果见BUILD.sha256。

    cd /home/jian/m6_seed_ws/docs/m6_seed
    bash build.sh
    bash test.sh > TEST.txt
    bash replay.sh
    python3 score.py
    python3 audit.py > AUDIT.txt
    python3 plot.py

G0为引导统一粗H0c，G1为引导静态混合H1c，PEAK_SEED未设置时无引导。不是历史G残差替换。每进程十二窗，原高斯求解内部固定8线程，进程按replay.sh串行。仓库相对路径从本目录解释。调度不读取测试参考。绝对时差≤5毫秒的官方地图相关位置离线评价。控制实验的走廊方向仅供干预与评价。帧总时间包含载入，核心时间扣除载入，保留IMU、点云处理、探针、求解、诊断写入和滤波。不含每次进程重建地图及复现历史初值前缀的时间，完整进程另列。probe_ms仅包住查表到初值拷贝逻辑。
TRAJECTORIES.csv.gz 包含全部新增预测、求解初值、匹配终值、后验、观测、参考误差和逐帧耗时。无引导不填探针列。RECEIPTS.txt.gz保留状态、收据及进程记录，零偏额外矩阵只来自H0c底座。PAIRED含历史和新窗口，FIRST_FRAME给出引导组首次匹配证据。EXPERIMENT_RESULTS中zero、plus、minus、both表示0、+1、−1和±1米合并，p09、m09、both09对应±0.9米。历史结果在本轮按同一位置配对集合汇总，不重新定位。图示受扰真实配对，未插值补齐缺失真值。
