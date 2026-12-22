# 复现及原始文件索引

在原研究机新建独立工作树，保留[第86节依赖](../m7_radix/REPRODUCTION.md)及其完整运行目录、[旧Geo](../m4_geo/REPRODUCTION.md)的生成源码、m4_deskew_ws原数据与运行器。build.sh核验依赖哈希。原实验先编译驱动和内核，驱动尚未完成时链接未生成可执行文件，编译结束后按同一命令链接。脚本显式等待。首次固定帧读取追加的32个矩阵元素造成列错位，仅修复一次离线解析，见parser_failure.log。保留原帧，未重跑。所有运行均用同一二进制版本，Full另用冻结原版。仅在空运行目录执行构建和实验。run.py已有完整输出则校验，不完整则停止。

    cd /home/jian/m4_heldout_ws/docs/m4_heldout
    bash build.sh
    bash serial.sh >../../run/serial.log 2>&1
    python3 -B score.py

run.py依次固定、短窗、整段。固定与短窗D7、S7各东后西。连续先Full，再7、19、31各D后S，逐臂东后西。子进程默认OpenMP与OpenBLAS各1，补偿和求解内显式8线程。全程仅一条轨迹运行。参考和物理轴只供评价，使用../m4_rt/evaluate_rt.py既有measure及../m7_radix/archive的同种子H轨迹。三维、沿轴和1秒相对为米，配对容差60毫秒。过程频率含启动，循环时间含点云读取，核心为循环扣PCD读取。保留惯性缺口。

archive每臂CSV含时间、输入输出、误差、逐帧耗时和选区。matrices.gz逐行帧号加三幅行优先4×4矩阵，依次为预测、配准、滤波。RECEIPTS.txt.gz包含固定和短窗原始输出及正式运行凭据。固定帧frames.csv只用前9个表头，后续32项为预测和独立配准矩阵，按run.py读取。固定表摘要哈希应以原selection.csv或凭据中的整数为准。tunnels.png与cost.png由score.py生成。没有实机或在线回放验收。
