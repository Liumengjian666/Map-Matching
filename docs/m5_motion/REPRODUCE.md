# 复现

重用冻结实验资源。准备研究分支自己的头文件，接入原 tracker 对象。G、F、H 的构图及历史轨迹不重复制作。

```bash
cd /home/jian/m5_motion_ws && mkdir -p run/tracker/hdl_localization && cp /home/jian/m4_frontend_ws/run/tracker/hdl_localization/pose_estimator.hpp run/tracker/hdl_localization/ && patch run/tracker/hdl_localization/pose_estimator.hpp docs/m5_motion/tracker_api.patch && ln -s /home/jian/m4_frontend_ws/run/{BIEVR,fast_gicp,vgicp_build} run/ && bash docs/m5_motion/build.sh && bash docs/m5_motion/test.sh
cd /home/jian/m5_motion_ws && bash docs/m5_motion/run.sh early K 200
cd /home/jian/m5_motion_ws && M4_LATE_FORK=2524 bash docs/m5_motion/run.sh late FK 2624
cd /home/jian/m5_motion_ws && bash docs/m5_motion/run_normal.sh normal
cd /home/jian/m5_motion_ws && python3 docs/m5_motion/evaluate.py "$PWD"
```

固定帧预注册 0、40、75、140、2524、2548、2557、2605，共八个。对实际候选从相同预测均值和 P 运行只读的完整更新数值对照，保留预测和配准输出及真实 K 后验。原有 F/H 轨迹仍单列。末段从真实 F 因果状态分叉。IILABS 两臂比较 K 不开和开启 M1，冻结 A/H/H+M1 从上轮按相同扫描共同比较。

首次试验的全矩阵判据可在独立复现目录用 `patch docs/m5_motion/subspace.hpp docs/m5_motion/v1_rank.diff` 恢复，再编译。初版命令输出目录可分别指定 `v1_early`、`v1_late`、`v1_normal`。默认源码是唯一修正版；修正后运行了相同三组命令和单元测试。
