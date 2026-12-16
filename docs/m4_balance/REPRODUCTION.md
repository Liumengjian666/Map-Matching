# 复现、数学及源码
独立工作树 /home/jian/m4_balance_ws，分支 research/m4-rt-balance。用户批准规划524de35c5，起点c8668d76e。GitHub提交顺序为预注册0a767c597、执行528c3e60b、轨迹ba11fa0bc、收据a1abbed64。本机28a3aec7a、0fdb71d7c、78de15dff、39186cb2a，按文件树回读。对照为[§63](../m4_deskew/REPORT.md)和[§64](../m4_budget/REPORT.md)，数据边界和许可见[§62](../m4_rt/REPRODUCTION.md)。

## 成熟依据与区别
[宾州州立大学STAT506第6课](https://online.stat.psu.edu/stat506/Lesson06)给出分层无放回和比例分配。若对固定有限总体各层独立简单随机抽样，每层数量k固定，层均值方差为(1−k/N)S²/k，S²为层内样本方差形式的有限总体方差。只适用于k>0。这里奇数格配额相互依赖，单点格可能未选，优化器也非加权均值估计，不能由此推出误差下降。对N=2m或2m+1取m或m+1，误差分别为0或半点。全帧取各m之和加奇数格数的一半下整，等于总数一半下整。前者控制空间覆盖计数，后者保证公平预算。

[PCL 1.10法向空间抽样](https://github.com/PointCloudLibrary/pcl/blob/pcl-1.10.0/filters/include/pcl/filters/impl/normal_space.hpp)本地normal_space.hpp第191–240行按法向分桶轮换。KISS-ICP 1ffa7d7512f10bfc8b1185095011fa31184019e3 的[VoxelUtils.cpp](https://github.com/PRBonn/kiss-icp/blob/1ffa7d7512f10bfc8b1185095011fa31184019e3/cpp/kiss_icp/core/VoxelUtils.cpp)第8–18行留单点。旧M1 selection.hpp 第145–208行按0.8米排序后分段匹配信息统计，涉及逐点地图查询。RMS的邻域方向直方图与§64的全局随机优先策略见[上轮文献及源码](../m4_budget/REPRODUCTION.md)。本轮单独实现空间比例配额，仅检验工程适用性，不主张算法原创。

## 工程
generate.py校验替换位置并把§63补偿前0.1米原格键传到§64抽样入口，保留同一质心顺序。balance.hpp按804进制解码，逐轴减401后向下整除10，82进制索引范围取决于原40米限距。表在进程内复用，每次按触碰项复位。两次线性分组，奇数格与格内点按固定整数哈希秩用nth_element分割，恢复原序。期望线性时间，表空间82³个桶及线性临时空间。格哈希高位区分于点哈希。只保证固定种子可复现，不主张密码学独立。索引传递计入总成本，budget_ms仅含抽样和打包。复用原全池方向检测、原高斯求解器和观测准入。
test.cpp覆盖802个坐标值和63个独立全排序对照。execute.py核初态、每帧点数与点号摘要、G首次选区前与H输出及首次预测一致、首20帧和完整前缀一致。score.py继承§62时标、参考、误差与事件。每组按单独方向/种子留存压缩轨迹，points为匹配实数，source为全池，id_hash对应原序下标。单张图中同色线可能重叠。图中轨迹为平移后东、北坐标。收据含状态、时间和检查日志。

## 空副本步骤
需要前序冻结的驱动、头文件、链接脚本及完整双洞本地输入。已有输出勿覆盖，检查BUILD.sha256。使用原8线程核，顺序运行。
 
    cd /home/jian/m4_balance_ws/docs/m4_balance
    mkdir -p ../../run/build
    ln -s /home/jian/m4_deskew_ws/run/{east,west,14-34,14-38} ../../run/
    bash build.sh >../../run/build.log 2>&1
    OPENBLAS_NUM_THREADS=1 python3 -Bu execute.py >../../run/serial.log 2>&1
    python3 -B score.py >../../run/score.log 2>&1
    bash pack.sh
