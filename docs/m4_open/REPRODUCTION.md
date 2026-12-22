# 原机复现

独立树 /home/jian/m4_open_ws，research/m4-open-scale。保留[第64节](../m4_deskew/REPRODUCTION.md)数据及其同机时标侧文件、[第88节](../m4_resp/REPRODUCTION.md)驱动对象、m4_geo_ws生成核、原研究机编译环境。不要覆盖既有run。在同一机器的新空实验目录执行。

    cd /home/jian/m4_open_ws/docs/m4_open
    bash build.sh
    sha256sum -c BUILD.sha256
    python3 -Bu run.py >../../run/serial.log 2>&1
    python3 -B score.py

只用run.py提供的完整环境，Gate同时指定GATE89与GEOMETRY。默认线程1，实际内核8分块。固定状态回放第64节H0c历史预测与滤波矩阵，固定frames.csv按帧号、纳秒、点数、迭代数、命中及16个终值矩阵元素读取，忽略原连续表头。正式臂均从初态独立递推，无历史状态回放，先常开再条件，各东后西。80帧烟测独立执行，校验连续前缀。已有输出仅复核。score.py引用第64节A、H0c、Geo原目录及.time，按第63节原measure统一算全程三维、沿轴、1秒相对与事件。拒收和惯性间隙均保留。WEST_EVENT只作离线对照，未用于切换。

archive内逐帧表含轨迹和误差，新增臂matrices.gz逐行帧号与预测、配准、后验三矩阵。RECEIPTS.txt.gz为运行凭据。MAP.csv记录细图明细摘要，原grid.csv保留在本机。match_ms包括方向判别、求解、终检及滤波，selection_ms是其内部方向检查计时。核心为total_ms扣PCD读取，含点时、分箱、运动补偿。吞吐含启动，历史跨批计时仅作筛查。

附加执行以下命令可从归档表导出原生事件所在连续开启段和两臂差异。只作离线解释。

    python3 -B event.py
