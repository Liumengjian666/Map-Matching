# 论文结果勘误

历史提交 0cc6f79640aff1f2963b2035727183550815fb46 把 BIEVR-LIO v2 Table III 的 RunwayD 结果 4.35 m / 10.8% 写作 TunnelD，并由此判断 55.41 m 复现失败。该论文对照和相应结论撤销。历史报告、真实轨迹和实测数字原样保存。本勘误覆盖旧 PAPER_TO_CODE_MAPPING、BASELINE_REPRODUCTION、REPORT 和历史结果 JSON/CSV 中错误的 TunnelD 论文栏值。Table III 无 TunnelS 或 TunnelD 列。 [论文原文 Table III](https://arxiv.org/html/2604.14421v2#S4.T3)

## Table III · ENWIDE

Ouster OS0‑128 Rev D 10 Hz，内置 IMU 100 Hz，手持，MS60 位置。长度来自独立论文实现资料中基于 ENWIDE 的序列长度，约数，原表未给出。 [官方数据](https://projects.asl.ethz.ch/datasets/enwide/) · [长度资料](https://github.com/usersky-cmyk/IF-LIO#32-enwide-dataset)

| 序列 | 轨迹长约 m | 作者 ATE RMSE m | 作者 10 m RE RMSE % |
| --- | ---: | ---: | ---: |
| IntersectionS | 279.47 | 0.231 | 0.7 |
| IntersectionD | 388.47 | 0.404 | 0.8 |
| RunwayS | 333.57 | 0.440 | 2.2 |
| **RunwayD** | 357.14 | **4.350** | **10.8** |
| FieldS | 232.70 | 0.159 | 0.3 |
| FieldD | 287.91 | 0.174 | 0.8 |
| KatzenseeS | 242.88 | 0.194 | 0.3 |
| KatzenseeD | 177.20 | 0.243 | 0.6 |
| TunnelS | 251.58 | — | — |
| TunnelD | 179.71 | — | — |

## Table IV · GEODE

作者 GEODE 实验使用 Livox Avia 与集成 IMU。Shield1 是 GEODE 官方 Shield_tunnel1_gamma，542 s，官方轨迹长 691.85 m，论文约写 700 m。作者说明相关纵向线索主要来自轨道床和侧墙凹槽。以下数值是原论文里程计结果。 [Table IV](https://arxiv.org/html/2604.14421v2#S4.T4) · [GEODE 序列目录](https://thisparticle.github.io/geode/)

| 论文序列 | ATE RMSE m | 10 m RE RMSE % |
| --- | ---: | ---: |
| Offroad 4 | 0.085 | 0.7 |
| Offroad 5 | 0.116 | 0.7 |
| Shield 1 | 0.256 | 2.1 |
| Shield 4 | 0.275 | 2.4 |
| Shield 5 | 0.146 | 1.3 |
| Tunneling 1 | 0.340 | 1.9 |
| Tunneling 2 | 0.096 | 1.2 |

## Table VII 与 Section V

在 Shield1，平面 HR 与有高度图但关闭图像切向导数的 HR 均失败。启用图像切向导数时，HR、随机双分辨率 RD、MID 双分辨率 ID 的 ATE 为 0.401、0.604、0.256 m。FieldS 对应 0.163、0.218、0.159 m，Cloister 为 0.059、0.113、0.053 m。Table VII 为单独消融，仅给 ATE 及部分运行开销。§IV-A 使用 evo 和位置点距 10 m RE，RE 超过 20% 时记失效并省略论文 ATE。作者未公布每项 evo 配对参数。§V 指出 ENWIDE Tunnel 是纯几何不足的例子，并说明图像空像素、稀疏数据、初值与动态结构限制。 [Table VII](https://arxiv.org/html/2604.14421v2#S4.T7) · [Section V](https://arxiv.org/html/2604.14421v2#S5)
