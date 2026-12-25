# 第94节复现

工作树 /home/jian/m7_swap_ws，research/m7-swap。远端起点fa5a7f194，预注册6b8c2b0cf，运行器cbb84d191。使用研究机既有只读 m4_swap_ws/run（第68节清单与缓存、参考评价、初态及全点程序）和 m7_radix_ws/run（第87节已冻结编译输入），原编译依赖见[上游复现](../m7_radix/REPRODUCTION.md)。不得在原产物目录覆盖。新检出后，在 docs/m7_swap 空运行区执行。测试需同版本输入，参考只在离线评价及合法首姿使用。无下载。

    mkdir -p ../../run
    python3 -B check.py | diff - inputs.txt
    bash build.sh >../../run/build.log 2>&1
    sha256sum -c build.sha256
    python3 -Bu run.py fixed smoke >../../run/test.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py >../../run/score.log

首次测试命令早于链接完成，退出127，未处理扫描。日志留在run/before_link。完成链接后通过校验才实际启动。未修改算法。固定态用全点历史三矩阵回放，连续实验不注入历史状态。前20帧附带对照查询，不用于计时。全量按Full、H7、U7、U19、H19、H31、U31，每组先东后西。单进程串行，默认线程1，补偿与匹配内部8线程。按总耗时扣点云加载得到核心，包含补偿、分箱、选择、优化、终检与滤波。端到端列含读取，process_hz含进程启动。RSS为进程峰值。无并行科研任务。

archive内每帧原始与实际点数、支撑、惯性缺口、轨迹、误差和计时，另存三矩阵。RECEIPTS.txt.gz为原始运行日志、固定状态、短窗、资源凭证与配置。IDENTITY.csv只要求全点历史矩阵逐字节相同，半采样比对短窗编号与完整段前缀。完整段max_xyz和group_ok为未启用自检占位。按各帧点数与时标而非哈希相同判断等预算。
