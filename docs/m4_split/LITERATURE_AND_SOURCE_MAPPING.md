# 成熟依据和边界

沿用[已有原文、版本与许可清单](../m2_r2_native/LITERATURE_AND_SOURCE_MAPPING.md)。[X-ICP](https://arxiv.org/abs/2211.16335)提供方向约束思路，未复现整套作者系统；DCReg消元依据见上述清单。因果资格实际使用 [direction.hpp](../m2_r2_native/direction.hpp) 26–84及136–157行。不得把此处投影称为成熟论文原版或原创性结论。

[BIEVR-LIO](https://arxiv.org/html/2604.14421v2) III-A至C及VI-C，作者[ccb78282](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)，[BSD许可](../m3_rep/BIEVR_LICENSE)。BIEVR/src/preprocess.cpp 68–165 的 sampleInformed 分出密集点与普通代表，common.h 55–61 定义先后拼接，ls_optimizer.h 154–182定义稳健累积。r4.hpp 42–110复用项目M4-R4索引及真实覆盖资格。仅使用原NDT高斯导出法向，不是原生NDT指数目标。未重跑作者完整里程计。
