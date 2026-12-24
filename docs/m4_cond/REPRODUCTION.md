# 原机复核

独立树/home/jian/m4_cond_ws，分支research/m4-conditional。使用[第89节](../m4_open/REPRODUCTION.md)已有冻结数据、代码及原驱动对象，保留m4_open_ws、m4_deskew_ws、m4_rt_ws、m8_full_ws及原编译依赖。以下为新空运行目录顺序，现有输出只复核不重复实验。gmr目录已存在可直接核对版本。

    cd /home/jian/m4_cond_ws/docs/m4_cond
    mkdir -p ../../run/build
    git clone https://github.com/AlexanderFabisch/gmr.git ../../run/gmr
    git -C ../../run/gmr checkout --detach 1ffc5413241fdd7e10db439a9101b56845bf32fe
    python3 -B gmr_test.py
    bash build.sh
    sha256sum -c BUILD.sha256
    python3 -Bu run.py >../../run/serial.log 2>&1
    python3 -B score.py

固定、20帧、正式均按东后西串行，环境1线程、内核显式8分块。固定用第64节预测及历史递推，不把固定终值送回后端。连续每帧独立预测、去畸变与一次真实配准，校验点数、时标、初态、烟测与连续前缀矩阵。沿用驱动H0c参数槽，实际Cond通过GATE89及generate.py编译的唯一新核启用。原数据合同及列语义见第89节。archive中两份Cond_matrices.gz各行帧号及预测、终值和后验行优先三矩阵。RECEIPTS.txt.gz含两地图数值检查、固定与烟测输出及正式计时。历史跨批时间用于筛查，核心扣PCD读入，含时标、补偿、方向、核计算、动态试探与UKF。无ROS1测试。

事后方向分解不参与准入。在同一目录执行下行后，以DIRECTIONAL.csv中的delta_sum横向除以三轴之和得到贡献占比。archive/east_Cond.csv.gz中按frame读取1783帧及此前最后一个qualified为1的帧。

    python3 -B breakdown.py
