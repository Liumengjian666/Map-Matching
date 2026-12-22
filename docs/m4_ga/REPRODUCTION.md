# 独立研究工作区复现
工作区 /home/jian/m4_ga_ws，research/m4-gate-all。沿用[第81节](../m4_ha/REPRODUCTION.md)和第80节原机依赖。保留 ~/m3_hv_ws/run/fixed/{east,west}_both/states 两个原历史文件，它们也保存在第80节RECEIPTS.txt.gz。新副本空run执行，现有输出仅复核，不视为新计时。

    cd docs/m4_ga
    bash build.sh
    source ../m3_tangent_rt/config.sh
    set -o pipefail
    python3 -Bu launch.py | tee RUN.log
    python3 -B score.py

build.sh 先校验作者适配及冻结桥对象。固定帧回放用旧H0c完整预测记录，只求解影子结果。launch.py 先检查图表快照、地图、传感器输入和初始状态；两洞固定和20帧冒烟后按东、西全程串行。驱动H0c实为高度图桥接口，正式没有旧解或真值输入。score.py 只在离线采用历史评价器，A、H0c、Off、Plane、Direction、Random取第64、77、80、81节存档。按每帧传感器时标严格配对，沿轴取建图首末水平轴；1秒相对位移分别转起点局部系，容差60毫秒。保留IMU间隙标记。持续严重事件为三维>0.5米持续≥1秒，间隔>0.2秒断开。峰值和吞吐来自进程收据。无ROS1或Orin验收。
