# 实际命令及输出布局

同一标准工作区中，以下命令可直接运行。每次回放需要新目录。开发窗矩阵保留初始 E3，E3R 专指终端拒绝后重跑冻结剖面的有限修复。

    cd /home/jian/p64_r3_q11_r5_t9_ws && D="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && "$D/build.sh" "$PWD/run/build_reproduce"

    cd /home/jian/p64_r3_q11_r5_t9_ws && D="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && T9_AUDIT=1 "$D/replay.sh" "$PWD/run/build_reproduce/causal" "$PWD/run/verify_scalar" development D0 1.9

    cd /home/jian/p64_r3_q11_r5_t9_ws && D="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && "$D/run_matrix.sh" "$PWD/run/build_reproduce/causal" "$PWD/run/reproduce"

    cd /home/jian/p64_r3_q11_r5_t9_ws && D="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && for A in F0 F1 F2; do "$D/replay.sh" "$PWD/run/build_reproduce/causal" "$PWD/run/reproduce_probe/development/$A/1.9" development "$A" 1.9; done

    cd /home/jian/p64_r3_q11_r5_t9_ws && D="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && for X in 0 1.9 -1.9; do "$D/replay.sh" "$PWD/run/build_reproduce/causal" "$PWD/run/reproduce_extra/development/E3R/$X" development E3 "$X"; "$D/replay.sh" "$PWD/run/build_reproduce/causal" "$PWD/run/reproduce_extra/development/C6/$X" development C6 "$X"; done

    cd /home/jian/p64_r3_q11_r5_t9_ws && D="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && python3 "$D/collect.py" "$PWD/run" "$D" && python3 "$D/test_bound_controls.py"

开发期先后使用 build、build_final、build_release、build_c6 生成目录。初始 build 中无缓存与 E3R 回退，build_final 增加 F/G1 探针，build_release 加入 E3R 拒绝回退，build_c6 加入完整六维粗细对照。完整候选位姿以 gzip 压缩。轨迹、逐帧实际提交、候选召回、独立审计和计时分别归档。真实录包回放命令见 ROS1_REPLAY.md。

    cd /home/jian/p64_r3_q11_r5_t9_ws && D="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && for A in D0 E0; do "$D/replay.sh" "$PWD/run/build_reproduce/causal" "$PWD/run/reproduce_paired_development/$A/1.9" development "$A" 1.9; done

    cd /home/jian/p64_r3_q11_r5_t9_ws && D="$PWD/docs/p64_r3_q11_r5_t9_coupled_profile_reuse_bounded_search" && "$D/ros_smoke.sh" "$PWD/run/build_reproduce/causal"
