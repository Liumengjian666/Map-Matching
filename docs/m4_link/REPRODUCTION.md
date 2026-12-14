# 本机复现

实验父 f7a80a79，接管 2355bec9，分支 research/m4-direction-link，独立工作树 /home/jian/direction_ws。复用已有 R6/R7/R8 依赖及同一冻结图。仅空 run 目录可重新试验。内部 H1 仅表示建表包含细层。LINK_ON 环境变量存在开启，取消设置回退 H0。固定帧独立建表，短窗按各段首帧原初始化连续运行。只读历史 H0 做输出复核。轨迹压缩文件中的 ratio 为最弱与最强平移谱比，chosen 是选入混合图的点数，fine 为终点最近细叶命中，active_ms 含初始线性化。x、y、z 为地图各轴位置 RMSE，rx、ry、rz 为参考局部相对旋转向量各分量 RMSE（度），参考姿态同样受原数据合同限制。wall_Hz 含冷启动。核对轨迹时读取完整参考再切取前100个时间，保留历史时标断言。
```bash
cd /home/jian/direction_ws/docs/m4_link && bash build.sh && python3 ../m4_r8/prepare.py
cd /home/jian/direction_ws/docs/m4_link && bash suite.sh fixed && bash suite.sh short && python3 evaluate_link.py
```

有限修正仅在首版结果冻结后执行，使用独立 run2 和同一份固定输入。在上级工作树的 docs/m4_link 运行。用 correction/observed.cpp 替换编译核，数据字典不变。离线评价先读取全长参考以满足 IILABS 全长时标核对，然后按前100个扫描取对应条目，不使用后续参考作估计。

```bash
cd /home/jian/direction_ws/docs/m4_link && mkdir -p ../../run2/build && cp ../../run/*.in ../../run2/ && python3 correction/make.py && bash correction/build.sh
cd /home/jian/direction_ws/docs/m4_link && bash correction/suite.sh fixed && bash correction/suite.sh short && python3 correction/evaluate_link.py
```
