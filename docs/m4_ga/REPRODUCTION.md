# 独立研究工作区复现
工作区 /home/jian/m4_ga_ws，research/m4-gate-all。沿用[第81节](../m4_ha/REPRODUCTION.md)和第80节原机依赖。保留 ~/m3_hv_ws/run/fixed/{east,west}_both/states 两个原历史文件，它们也保存在第80节RECEIPTS.txt.gz。新副本空run执行，现有输出仅复核，不视为新计时。

    cd docs/m4_ga
    bash build.sh
    source ../m3_tangent_rt/config.sh
    set -o pipefail
    python3 -Bu launch.py | tee RUN.log
    python3 -B score.py

build.sh 先校验作者适配及冻结桥对象。固定帧回放用旧H0c完整预测记录，只求解影子结果。launch.py 先检查图表快照、地图、传感器输入和初始状态；两洞固定和20帧冒烟后按东、西全程串行。驱动H0c实为高度图桥接口，正式没有旧解或真值输入。score.py 只在离线采用历史评价器，A、H0c、Off、Plane、Direction、Random取第64、77、80、81节存档。按每帧传感器时标严格配对，沿轴取建图首末水平轴；1秒相对位移分别转起点局部系，容差60毫秒。保留IMU间隙标记。持续严重事件为三维>0.5米持续≥1秒，间隔>0.2秒断开。峰值和吞吐来自进程收据。无ROS1或Orin验收。

    python3 -B paired.py

复核首次启用前与历史Plane逐帧一致。exposure.png的累计曲线正值表示GateAll平方误差较小，不按分段更改主判。

首次评分脚本把历史Plane当作本次新增输出，找不到文件。唯一工程修正 ad6ca049a 只补全历史对照路径。正式运行器与结果未变。修正前记录八个原始输出摘要，重新执行离线评分（标准输出保存为SCORE.log）与图表后校验：

    sha256sum -c TRAJECTORIES.sha256
