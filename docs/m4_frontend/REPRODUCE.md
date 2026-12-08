# 复现命令

默认使用工作区中的已有依赖。地图及原始 bag 只读，IILABS 只使用旧 DIFF 投影回波构建高度图，三个 OMNI 数据不参与建图。

```bash
cd /home/jian/m4_frontend_ws && mkdir -p run && ln -s /home/jian/m4_surface_ws/run/{BIEVR,tracker,fast_gicp,vgicp_build} run/ && bash docs/m4_frontend/build.sh
cd /home/jian/m4_frontend_ws && bash docs/m4_frontend/run.sh early H 200
cd /home/jian/m4_frontend_ws && M4_LATE_FORK=2524 bash docs/m4_frontend/run.sh late FH 2624
cd /home/jian/m4_frontend_ws && bash docs/m4_frontend/run_normal.sh normal
cd /home/jian/m4_frontend_ws && python3 docs/m4_frontend/evaluate.py "$PWD"
```

尾窗 H 从第 2524 帧前的 F 因果状态分叉。为得到该状态，重放冻结 F 的前缀，H 仅在之后的 100 帧作独立运行。统计严格关联的共享 52/25 配对。固定 F 在早窗和完整对比的指标从历史文件读入。保留第一次准入结果和唯一修正版。
