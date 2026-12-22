# 原研究机复核
/home/jian/m7_radix_ws，research/m7-radix。依赖[第85节](../m7_early/REPRODUCTION.md)未变的三份研究树 m7_early_ws、m4_balance_ws、m4_deskew_ws，含编译脚本、冻结输出和实测原始数据。新空工作树执行如下。历史首20帧profile只在空目录做一次。已有输出勿重跑profile.sh，run.py只复核已有完整结果且遇不完整输出停止。

    cd /home/jian/m7_radix_ws/docs/m7_radix
    mkdir -p ../../run
    bash build.sh profilebuild >../../run/profile.log 2>&1
    bash profile.sh >>../../run/profile.log 2>&1
    bash build.sh build >../../run/build.log 2>&1
    bash serial.sh >../../run/serial.log 2>&1
    python3 -B score.py

profile.sh核对原版H7前20帧三矩阵与历史一致。profile.csv分项原始数据使用两个方向前缀，PROFILE.csv列出相同种子首20帧计时。实际连续隔离运行，Full、7、19、31分别先东后西。默认线程1，运动与求解内部8线程，Full为原版二进制。核心为离线每帧总时长扣PCD读取，计入点时、分箱、选择、补偿、配准、终检、UKF。front_ms包含选择，不与分项重复加总。分项中位不可直接加和。process_hz含启动。历史第85节耗时跨批，仅描述。全点与新调度和排序联合比较，不分摊独立因果提速。

archive有完整轨迹、误差、矩阵，RECEIPTS.txt.gz含运行日志、资源与前缀。GATES.csv各百分数负为下降，vs85相对同种子上一版。IDENTITY.csv半采样的reference_sha是第66节历史矩阵（与第85节逐字节一致），哈希不等不表示选中点号改变。每帧时标精确，1秒相对配对容差60毫秒。按位置误差超过0.5米持续至少1秒统计，参考间隔超过0.2秒切断。离线评分未用于在线触发或调参。
