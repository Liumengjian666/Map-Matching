# 原机复现
保留已有原始资产和构建产物，只在独立新副本运行。需要 §62 的 m4_rt_ws 和 §63 的 m4_deskew_ws 真实输入、历史结果及 §63 固定二进制。东向缓存若已清理，先用桌面 NDT磁盘清理_20261224/cache_restore.py 从已存 bin 恢复并核验，不需要下载。运行器不会覆盖已存在的运行目录。计时前停止竞争任务，禁止并行。
以下命令每行独立，第一行仅适用于新副本。原工作树 classic_hdl_ws 的实际运行已保存，重评分可只在副本中解压归档或读取本地 run。归档 CSV 中含参考坐标，严禁回灌给配准。

    git -C /home/jian/classic_hdl_ws worktree add --detach /home/jian/hdl_replay_ws research/classic-hdl
    cd /home/jian/hdl_replay_ws/docs/hdl_rt
    bash build.sh
    python3 -Bu run.py >../../run/serial.log 2>&1
    python3 -B score.py

历史运行器及源码路径见 [§63](../m4_deskew/REPRODUCTION.md)，M8 评价截取 2d141be7a 中 evaluate.py 前34行。运行器以绝对路径校验两份官方动态库及既有 H0c 可执行文件，沿用 Noetic、PCL 1.10、系统 libusb。官方库含未用 CUDA 分支，链接器允许动态库延迟解析未用符号，执行仅实例化 CPU NDT。主机 Ryzen 7 5800H。HDL 环境 OMP_NUM_THREADS=8 且 NDT 显式8，H0c 继承环境1并在前端和匹配内部显式8，OPENBLAS_NUM_THREADS=1。不同二进制、代码路径与编译配置，系统成本实测不等于单个算法净加速。全段 wall 包括进程初始化及落盘。计时不含离线参考、画图与压缩。

核查归档（不启动定位）：

    cd /home/jian/classic_hdl_ws/docs/hdl_rt
    sha256sum -c ARCHIVE.sha256

附加同帧计时与图在 score.py 后执行：

    python3 -B control.py

archive 中 *_raw 为历史未补偿分支，A 为历史补偿分支，H0c 与 HDL 为本批。H0c 无控制台输出，空日志未上传。完整重新运行与历史结果的最后几位及耗时可能随线程调度和硬件变化。
