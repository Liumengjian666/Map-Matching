# M8 补充数据资格与基准

**三库完整统一基准待补齐。** FusionPortable 与 Newer College 保留资格 BLOCKED。Boreas 的官方 ENU 坐标、跨走航标定、逐点时间、原始惯性流和公开参考已实测核对，其跨季固定图首20秒基线通过，仍需全路线冻结地图与同协议回放。IILABS 是已接触走航的条件性补充结果，不能替代三库独立泛化。

## IILABS Slippage 实跑

一次性动捕初值让两个冻结基线通过预定20秒短窗。完整评价覆盖910/910扫描和910条共同 OptiTrack 参考。NDT 的 ATE RMSE 为39.78 mm，1 s平移RPE为13.28 mm；GICP 分别为30.62 mm和12.93 mm。两者均无超过0.50 m持续至少1 s的严重失锁。此前同一资产感知粗定位选择了错误模式，参考误差7.693 m。新结果评估已知初值跟踪；原先感知初始化失败记录继续有效。

| 共同采样后端 | 平均点数 | ATE RMSE (mm) | 1 s 平移 RPE (mm) | 核心中位 (ms) |
|---|---:|---:|---:|---:|
| 全点 NDT | 10876 | 39.78 | 13.28 | 42.33 |
| M1-R1 | 5438 | 39.82 | 13.35 | 28.11 |
| 随机，三种子范围 | 5438 | 39.59–40.18 | 14.06–14.18 | 21.78–23.04 |
| 单次标准体素 0.18 m | 6011 | 39.35 | 12.64 | 16.85 |
| RMS 作者机制适配 | 5054 | 38.56 | 13.41 | 29.26 |

M1 相对同 runner 全点减点50.002%、核心中位下降33.59%，ATE和RPE各增加0.12%和0.57%，未新增失锁。相同点数的三种子随机核心中位全部更低。M1 的 RPE 优于随机，但改善不足20%，计算也更高。体素比 M1 多10.54%点，略出原10%近预算带，作为精度—耗时参照。RMS约少7.06%点、ATE更低，不能登记M1独立优势。全点 T11 NDT 与 M8 全点的输出逐帧一致；T11 与 M8 构建、诊断及计时跨度不同。选择用 M8 全点作为采样计时分母，保留两者全部读数。T11 与 M8 仍需在独立设备环境做同工况复测，本文吞吐只指离线处理。

[完整量化表](COMPARATIVE_RESULTS.csv) · [轨迹与精度—耗时图](IILABS_TRAJECTORY_AND_ACCURACY_COST.png)

## Boreas 冬季冻结图与春季首窗实跑

首窗193帧全部输出并关联到官方 POSPac，对应查询约58 m净位移。两个方法均无超过0.50 m持续至少1 s的事件。位置参照仍与输入 IMU 同硬件。此处只验收短窗真实地图覆盖和跨季坐标链。

| 基线 | 位置 ATE RMSE (m) | 1 s ENU位移误差 RMSE (m) | 最大位置误差 (m) | 核心中位 (ms) | 端到端 P95 (ms) | 离线吞吐 (Hz) |
|---|---:|---:|---:|---:|---:|---:|
| NDT | 0.175 | 0.056 | 0.224 | 313.32 | 436.73 | 2.96 |
| GICP | 0.163 | 0.053 | 0.211 | 586.44 | 781.11 | 1.60 |

两者共用约77,962个平均实际匹配点。没有运行完整走航或延伸到地图范围外。本轮未将局部支持据此外推到全路，未登记跨场景泛化或自然退化恢复。Boreas 的观察范围包含普通道路起行，不能与 Shield1 走廊失锁直接比较。 [完整数值](COMPARATIVE_RESULTS.csv) · [Boreas 轨迹与位置误差](BOREAS_SHORT_TRAJECTORY.png)

## 开放数据资格

- **FusionPortable** 本机有完整 corridor 查询归档及历史 Leica 图和轨迹；复用其时序审计。Building 的官方原始包由 HTTP 范围读取得到正确7z头和36.63 GB大小，已取得完整660516 B参考，本地存在6.34 GB独立建筑测绘归档。正式缺口是该建筑全段查询及可追溯的物理参考原点和时标；corridor 的未决共框不能以拟合估计轨迹修补。
- **Newer College** 在外盘找到 Short 的8001条不重复扫描时标，横跨1529.97 s且有2850处间隔超过0.2 s。官方 PLY 及参考下载端返回合法206，已有 Leica 50 m ROI。保留 RS_C1 与机器人 Base 参考导出轴语义冲突，不能用本轮拟合或误差选解释。独立测绘图与由图生成的参考分别标记。
- **Boreas** 公共两走航 LiDAR 合计93.22 GB。完整参考中的查询车路径到冬季车辆路径最近横平面距离中位0.54 m、P95 2.61 m、最大7.23 m。该统计是路线重叠资格检查，不能当作每扫描地图支撑或作为定位权重。候选日期为本轮自选有公开参考的配对，2Fast-2Lamaa 正式 leaderboard 建图日期为2020-11-26。
- **MulRan** 核查 DCC01/DCC02 公开候选。尚未取得具有共同初始化协议的本地 map/query 成对资产。GEODE Shield1 是消融/专项场景，历史同录包去返程开发协议、纵向精度FAIL与10 Hz链路PASS继续单列。

[数据清单](DATASET_MANIFEST.csv) · [地图、参考与初值合同](MAP_GT_INIT_CONTRACT.md) · [资格判定](BASELINE_QUALIFICATION.csv)

历史 GEODE Shield1 留档，676 条严格共同参考。以下为同一录包不共扫描的去返程协议，条件坐标口径与新跑的 IILABS/Boreas 不混算。

| 历史臂 | 轴向 RMSE (m) | 10 m 轴向相对 RMSE (m) | 条件三维 RMSE (m) |
|---|---:|---:|---:|
| A | 206.200 | 1.335 | 206.230 |
| B | 191.893 | 1.207 | 191.895 |
| F | 1.010 | 0.827 | 5.741 |
| J | 1.412 | 0.957 | 1.434 |

J 三维误差下降、纵向验收 FAIL、10 Hz ROS 数据链 PASS 是三项不同结论。仅保留历史证据，不合并到本轮跟踪误差。 [M7 原始连续结果](../m7_lean/CONTINUOUS_LOCALIZATION_RESULTS.csv)

## 科研判定

本轮没有建立三个经典公开数据集的完整同协议结果。不能判断既有失败是否全部由 Shield1 场景引起，也没有多数据集自然失锁恢复证据。IILABS 补证支持 M1 的 NDT 减点和计算收益，但未达成熟同预算采样竞争门槛。M0～M7 冻结，既有 Shield1 失锁和论文判定保持原证据等级。停止等待验收。

## 复现入口

以下命令在该工作区根目录执行。历史编译器和数据依赖路径继承 M8/T11。轨迹及表格用有权限的本地原始资产复现。

```bash
/usr/bin/python3 docs/m8_supplement/prepare_iilabs.py /home/jian/m8_final_ws/run/slippage /home/jian/m8_final_ws/run/data/ref.bag /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/MAP_MANIFEST.json "$PWD/run/iilabs_v2"
bash docs/m8_supplement/run_iilabs.sh short
bash docs/m8_supplement/run_iilabs.sh full
bash docs/m8_supplement/run_iilabs.sh sampling
/usr/bin/python3 docs/m8_supplement/evaluate_iilabs.py run docs/m8_supplement
/usr/bin/python3 docs/m8_supplement/plot.py docs/m8_supplement
```

## Boreas 资产准入命令

元数据与分辨率审计读取公开 S3，冬/春下载仅包含预先声明的120帧与193帧。下列离线入口共用 T11 的冻结 NDT/GICP，64位时间标签确认至扫描中心。

```bash
mkdir -p run/asset_probes
for seq in boreas-2020-12-18-13-44 boreas-2021-04-08-12-44; do curl -fsSL "https://boreas.s3.amazonaws.com/$seq/applanix/lidar_poses.csv" -o "run/asset_probes/${seq}_lidar_poses.csv" && curl -fsSL "https://boreas.s3.amazonaws.com/$seq/calib/T_applanix_lidar.txt" -o "run/asset_probes/${seq}_T_applanix_lidar.txt" || exit 1; done
curl -fsSL https://boreas.s3.amazonaws.com/boreas-2021-04-08-12-44/applanix/imu_raw.csv -o run/asset_probes/boreas_apr_imu_raw.csv
python3 docs/m8_supplement/probe_boreas.py run/asset_probes
python3 docs/m8_supplement/fetch_boreas_prefix.py run/asset_probes
python3 docs/m8_supplement/prepare_boreas_prefix.py run/asset_probes run/boreas_short
bash docs/m8_supplement/run_boreas.sh
/usr/bin/python3 docs/m8_supplement/evaluate_boreas.py run docs/m8_supplement
```

计时硬件为 AMD Ryzen 7 5800H，16逻辑核，配准程序用冻结的8线程 NDT 配置，OMP/BLAS 环境均为1。所有定位臂串行执行，后台资产下载属于同机 I/O 负载。GICP 使用冻结 PCL 实现，最多25迭代、1 m对应门限、变换容差0.001。GICP与NDT各自实现本身的线程行为不同。同后端采样计时用于验收，独立设备复测未做。
