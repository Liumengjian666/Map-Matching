# 本机复现

实验父 f7a80a79，接管 2355bec9，分支 research/m4-direction-link，独立工作树 /home/jian/direction_ws。复用已有 R6/R7/R8 依赖及同一冻结图。仅空 run 目录可重新试验。内部 H1 仅表示建表包含细层。LINK_ON 环境变量存在开启，取消设置回退 H0。固定帧独立建表，短窗按各段首帧原初始化连续运行。只读历史 H0 做输出复核。轨迹压缩文件中的 ratio 为最弱与最强平移谱比，chosen 是选入混合图的点数，fine 为终点最近细叶命中，active_ms 含初始线性化。x、y、z 为地图各轴位置 RMSE，rx、ry、rz 为参考局部相对旋转向量各分量 RMSE（度），参考姿态同样受原数据合同限制。wall_Hz 含冷启动。核对轨迹时读取完整参考再切取前100个时间，保留历史时标断言。
```bash
cd /home/jian/direction_ws/docs/m4_link && bash build.sh && python3 ../m4_r8/prepare.py
cd /home/jian/direction_ws/docs/m4_link && bash suite.sh fixed && bash suite.sh short && python3 evaluate_link.py
```
