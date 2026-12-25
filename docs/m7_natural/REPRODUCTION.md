# 原双洞低成本均匀前端

独立工作树 /home/jian/m7_natural_ws，分支 research/m7-natural，规划47b0641c7，基点9d54bb16c，远端预注册f3a2cf584，驱动afa0f4e65。只在新研究工作树 docs/m7_natural 下使用，已有输出切勿覆盖。初始依赖为本机 m4_rt_ws、m4_deskew_ws 的原双洞冻结图、输入与首状态，以及第94节 m7_swap_ws 的编译产物。原始数据不重下。编译和链接依赖见[第94节](../m7_swap/REPRODUCTION.md)，本次直接复用原二进制与摘要。复核输入用inputs.txt，实际运行日志为test.log与serial.log。

    mkdir -p ../../run
    ln -s /home/jian/m7_swap_ws/run/build ../../run/build
    sha256sum -c ../m7_swap/build.sha256
    python3 check.py | diff - inputs.txt
    python3 -Bu run.py fixed smoke >../../run/test.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py

首次取得归档后可在重新生成结果前运行 `sha256sum -c ARCHIVE.sha256` 校验；重新计时会改变文件。固定态仅种子7以历史全点因果状态回放，首中末各一。每个种子每方向另验开头20帧，检查选点、补偿坐标及支持，不能引用其附加核对成本为正式耗时。完整运行不注入历史状态，仅同首姿，独立滤波。全源组数对照第64节，选点摘要逐帧核对第65节。每种子先东后西，内部8线程与外层单线程。核心为单帧总耗时扣点云载入，保留点时读取、分箱、选择、运动补偿、匹配和滤波。完整进程吞吐含启动，计时与历史全点同机跨批，仅作筛查。ARCHIVE清单外的原始数据与临时运行树不上载。

## 理论与源代码

复用[分层和均匀选择合同](../m7_swap/MATH_AND_SOURCE.md)、[原始格分箱与排序](../m7_radix/MATH_AND_SOURCE.md)及[点时补偿原文与实现](../m7_early/MATH_AND_SOURCE.md)。run.py设置UNIFORM_SWAP，沿用第94节build.sh中selectSwap、half64::select。对每帧N个0.1米质心组的编号、种子、帧号计算固定散列，取最小floor(N/2)项，保持原序。先确定组号，仅对选中组的原始成员按原点时补偿。当点池与预测相同时，提前选择不改变组成员，组内浮点累加次序可造成微小差异，经闭环传播后不要求轨迹逐位一致。后端保持统一1米H0c归一化高斯混合、250点守卫、至多一次UKF更新。全点与本次mix.o均为0e3c00f1b07a1502c9e8b41ed6a528f277903fe40bf8b405b8735a943ee236d4。

score.py复用原m4_rt评价。轨迹位置差投影到建图首末水平轴，以有符号差的均方根评价纵向；1秒相对误差在各自起点坐标下比较平移，时间误差≤60毫秒。位置误差超过0.5米且持续至少1秒才记严重事件，间隔超过0.2秒切断。原生A事件掩码仅作事后评价，绝不反馈定位。COMPARISON中H为历史分层、Full为历史全点，U为本次。archive含完整轨迹与三矩阵，RECEIPTS含资源、短窗及日志。正式段group_ok和max_xyz不作证据。
评分后运行 python3 -B compare.py 可复核历史同点号与分层差异。远端评分a8d61769e，数据d187dbaf8。
