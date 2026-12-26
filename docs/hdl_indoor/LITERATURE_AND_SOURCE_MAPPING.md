# 第100节 · 既有经典对照

沿用[第92节文献与源码](../hdl_rt/LITERATURE_AND_SOURCE_MAPPING.md)及[第99节补偿边界](../hdl_deskew/MATH_AND_SOURCE.md)。Koide等 ICRA 2024 DOI 10.1109/ICRA57147.2024.10611195 表 I/II，Park等 JFR 2024 DOI 10.1002/rob.22392 图9将HDL列为先验定位对照。会议不列中科院分区，期刊当年分区未核实。本次不复制各论文的外部辅助传感器、人工重置或二次对齐。

[HDL Localization](https://github.com/koide3/hdl_localization/tree/de2dc7769aa2412876d05ae6161408d3295b6a3c) BSD-2-Clause，pose_estimator.cpp 19–55、75–102、143–219；[ndt_omp](https://github.com/koide3/ndt_omp/tree/5495fd9214945afcb4b35d5a1da385e405c52bf9)许可按原仓文件头。用已验证二进制，哈希见 INPUT.sha256。执行作者CPU核心，开启IMU。地图使用已冻结目标，未使用ROS地图服务再次滤波。未复现消息传输与重定位。历史P63 Hard的2375帧合同与本次五段不同。未见相同序列与相同输入链路的重复记录。

[A的来源](../m4_r6/REPRODUCTION.md)及[H0c统计](../m4_r9/COVARIANCE_SOURCE_AND_MATH.md)均为历史结果。原生为1米DIRECT7指数奖励。H0c使用统一1米尺度与逐点归一化概率目标，不含自适应子格。两系统的性能不能证明选点或多分辨率收益。
