# 复现与验收
工作区 /home/jian/m3_hv_ws，research/m3-height-value。在新副本空run下执行。先按[第77节](../m3_tangent_rt/REPRODUCTION.md)保留原本机历史输入、编译器、作者依赖、Boreas两库地图快照和原版生成文件。无需下载或重建。原始测次及大文件不提交。不得在已有结果目录中当成新计时。每条命令单行。

    cd docs/m3_hv
    bash build.sh
    source ../m3_tangent_rt/config.sh
    set -o pipefail
    python3 -Bu launch.py | tee RUN.log
    python3 -B score.py

launch.py 校验地图哈希、时标、IMU、锚点、初始状态及支持。按固定、20帧冒烟、东全程、西全程顺序执行。桥参数H0c沿用历史驱动名，链接对象为高度图适配器。固定重放用历史H0c完整矩阵重建，0和1分别为Off和Plane。正式只跑Plane。score.py只离线读取参考，A和H0c来自 ../m4_deskew/archive，Off来自 ../m3_tangent_rt/archive。新轨迹和全矩阵在archive，进程报告在RECEIPTS.txt.gz。过程计时不跨臂并行，历史成本有跨批限制。

描述性附图按完整时间顺序等帧四分，仅作事后解释，不改变验收。

    python3 -B paired.py
