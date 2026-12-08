# 单行复现命令

沿用 M5 冻结 tracker 头、作者源码及编译产物，研究工作区独立。各命令在公共录包、独立冻结图及历史因果交接资源存在时运行。

```bash
cd /home/jian/m6_recovery_ws && mkdir -p run && ln -s /home/jian/m5_motion_ws/run/{tracker,BIEVR,fast_gicp,vgicp_build} run/ && bash docs/m6_recovery/build.sh
cd /home/jian/m6_recovery_ws && M6_FIXED_DIAGNOSTIC=1 M4_LATE_FORK=2524 bash docs/m6_recovery/run.sh fixed FR 2624
cd /home/jian/m6_recovery_ws && bash docs/m6_recovery/run.sh early R 200
cd /home/jian/m6_recovery_ws && M4_LATE_FORK=2524 bash docs/m6_recovery/run.sh late FR 2624
cd /home/jian/m6_recovery_ws && bash docs/m6_recovery/run_normal.sh normal
cd /home/jian/m6_recovery_ws && python3 docs/m6_recovery/evaluate.py "$PWD"
```

初版复核可在独立副本中把 recovery.hpp 的 radiusSearch 半径从 16 改回 8，重新构建；固定诊断输出存到 v1_fixed 后，再运行下列命令。初版与修正版共享冻结的诊断时刻。

```bash
cd /home/jian/m6_recovery_ws && M6_FIXED_DIAGNOSTIC=1 M4_LATE_FORK=2524 bash docs/m6_recovery/run.sh v1_fixed FR 2624 && python3 docs/m6_recovery/audit_axis.py "$PWD"
```
