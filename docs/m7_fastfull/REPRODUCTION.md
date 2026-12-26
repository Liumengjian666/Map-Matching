# 第103节原机复核
独立研究树 ~/m7_fastfull_ws，research/m7-fastfull，规划40e607ee2，基点f17de526f。依赖原机第87节 m7_radix_ws/run/build、第64节 m4_deskew_ws、m7_natural_ws、m1_centroid_ws 和相应历史输出。按原机[第87节环境](../m7_radix/REPRODUCTION.md)复核。同一机器原编译、内核显式8线程、环境OMP_NUM_THREADS=1，依次东后西。仅在空运行目录复建，已有数据只核验。

    cd /home/jian/m7_fastfull_ws/docs/m7_fastfull
    sha256sum -c ARCHIVE.sha256
    bash build.sh
    python3 -Bu run.py fixed smoke >../../run/check.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py

Boreas Road Trip 同日不同走航，东14-28地图和14-38查询，西14-44地图和14-34查询，已知起始位姿、共享硬件的融合参考，仅条件性对照。后续参考只离线使用，未重新对齐。1秒相对运动时间容差60毫秒，三维超0.5米至少1秒且间隔不超过0.2秒计严重段，西洞原A历史209帧仅作解释。完整保留惯性间隙。archive含新轨迹和zero（帧号及预测、匹配、后验矩阵）、desk.csv逐帧耗时。历史轨迹从第87、95、102节归档读取，不重跑。GATES.csv 的差异均为相对列base的比值减1，Fast自身无半采样节时资格要求。
