# 成熟机制继承

继承[第92节文献与作者版本](../hdl_rt/LITERATURE_AND_SOURCE_MAPPING.md)，Koide等 ICRA 2024 DOI 10.1109/ICRA57147.2024.10611195 表I/II及Park等 JFR 2024 DOI 10.1002/rob.22392 图9为经典先验定位系统选择依据。未核实期刊对应年度分区。作者 [HDL Localization](https://github.com/koide3/hdl_localization/tree/de2dc7769aa2412876d05ae6161408d3295b6a3c) BSD-2-Clause，[ndt_omp](https://github.com/koide3/ndt_omp/tree/5495fd9214945afcb4b35d5a1da385e405c52bf9) 许可按原库及文件头，二进制校验见 INPUT.sha256。只执行中央处理器配准与作者滤波核心。完整机器人通信系统没有运行。

继承[运动学与源码对应](../m4_deskew/REPRODUCTION.md)。Vizzo等 KISS-ICP，IEEE RA-L 2023，DOI 10.1109/LRA.2023.3236571，III-A式4恒速近似。[MIT代码](https://github.com/PRBonn/kiss-icp/blob/1ffa7d7512f10bfc8b1185095011fa31184019e3/cpp/kiss_icp/core/Preprocessing.cpp#L56-L80)用相对变换插值到末端。本项目复用既有中点因果近似，不是KISS-ICP复现。应用于HDL属于公平对照，不申报算法创新。
