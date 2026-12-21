# 本机复现
独立工作区 /home/jian/m3_tangent_rt_ws，分支 research/m3-tangent-rt。不要覆盖历史数据。使用空run的新工作树，从项目根目录逐行执行。原始数据不上传。需先按第64、70节复原同名工作区与外部依赖，特别是 ~/m4_rt_ws/run 的四个原始测次、~/m4_deskew_ws/run 的运动补偿输入和冻结 driver.o、历史H0c全矩阵 zero、~/shield1_mechanism_ws/run/install 的作者库、同目录源和 ~/m4_handoff_ws/run/BIEVR 的导入头。执行环境 Ubuntu ROS Noetic，TBB上限8，运动补偿显式8线程。

    cd docs/m3_tangent_rt
    mkdir -p ../../run/build
    source config.sh
    g++ freeze.cpp "${opts[@]}" -o "$b/freeze"
    python3 -Bu map.py >MAP.log
    bash build.sh
    bash fixed.sh
    set -o pipefail
    python3 -Bu launch.py | tee RUN.log
    python3 -B score.py
    python3 -B onset.py

实际首次建图和编译均在计时前。MAP.log 保存建图帧数、回波、格数、有效图表、字节数和SHA256。复现时先与归档摘要核对。原始数据MD5及点时统计在各向map.csv。launch.py 核对输入合同、地图、状态、每帧数量时标与终检，先固定再冒烟，后以东F、东Off、西F、西Off串行，实际输出目录分别为 fixed、smoke、full。各进程单独加载冻结图。每臂一条正式轨迹，不用历史状态重置。并行浮点规约可能产生末位差，协议不要求独立运行位姿逐位相同。
 
score.py 仅读取第64节 evaluate_rt.py 中截至结果记录的统一评分片段。参考时标逐帧相等，1秒相对运动取最近时刻且差≤60毫秒，参考与估计各自用起始姿态逆转，沿轴为固定建图首末水平投影，非逐点道路切线。全段三维误差>0.5米持续至少1秒，间隔超过0.2秒断开。H0c两洞均零事件，所以本轮F有任何事件就不通过。核心时间扣点云载入，含点时文件与补偿，进程吞吐另含初始化。archive中的压缩时序含选择数、终点、后验、支撑、时间和误差。RECEIPTS 包括固定状态、冒烟、全程进程时间，archive内matrices.gz保留全部预测、匹配和后验矩阵。历史数据无上载重复。
