# 在原研究机复核
目录 /home/jian/m7_early_ws/docs/m7_early，分支 research/m7-early。依赖[第66节](../m4_balance/REPRODUCTION.md)原机工作树 m4_balance_ws/run 中生成的驱动、全精度矩阵zero、budget.csv、smoke与full记录，以及[第64节](../m4_deskew/REPRODUCTION.md) m4_deskew_ws/run 的正式输入、前缀、同机Full可执行文件与混合核对象。无下载。历史数据须按原记录恢复，不得把查询扫描用于构图。新工作树按下列顺序逐行执行。已有工作树直接复核，会读取已完成结果，不会再次计时或覆盖轨迹。

    cd /home/jian/m7_early_ws/docs/m7_early
    mkdir -p ../../run/build
    bash build.sh >../../run/build.log 2>&1
    bash serial.sh >../../run/serial.log 2>&1
    python3 -B score.py

build.sh核对历史对象与源码，调用原test.cpp并生成新驱动。BUILD.sha256与RUN.log记录本次构建及实际执行。run.py使用各自冻结初值、帧序及前缀，按实际扫描顺序进入UKF。固定回放使用H7历史预测、观测和后验，独立校验，不进入正式输入。固定帧表仅写前8列状态信息，后接本帧补偿记录。短窗额外执行原补偿路径核对。完整段禁用历史回放，离线才读历史结果和参考。所有对照串行、同机、混合求解核相同，内部OpenMP 8线程，默认环境线程数1。首帧和惯性缺口均保留。核心定义为每帧总时间扣除原扫描PCD读取，含点时读取、补偿、分组、滤波与匹配。front_ms含pick_ms，match_ms含校正。分项中位数不可直接相加。进程吞吐含启动，端到端为离线循环，未测ROS传输。Full使用原驱动，记录原补偿幅度统计。新驱动额外记参与补偿回波数与索引摘要，未做全源运动幅度统计。耗时差涵盖输入搬运和统计差异。

archive保存完整逐帧表与三种矩阵，EQUIVALENCE.csv核验预测、匹配、后验文本摘要。RECEIPTS.txt.gz按相对路径收录实际time、状态和工程输出。GATES.csv的百分数为新组相对同批Full增量，负值代表下降。历史第66节耗时跨批仅列作参考。
