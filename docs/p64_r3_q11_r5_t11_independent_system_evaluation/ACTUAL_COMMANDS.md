# 实际复现入口

    cd /home/jian/p64_r3_q11_r5_t11_ws && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && "$D/build.sh" "$PWD/run/reproduce_build"

    cd /home/jian/p64_r3_q11_r5_t11_ws && source /opt/ros/noetic/setup.bash && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && mkdir -p "$PWD/run/reproduce_assets" && for W in fine turn east west; do /usr/bin/python3 "$D/public_inputs.py" "$W" "$PWD/run/reproduce_assets"; done

    cd /home/jian/p64_r3_q11_r5_t11_ws && source /opt/ros/noetic/setup.bash && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && curl -fsSL --max-time 110 'https://open-datasets.inesctec.pt/Aja94l1j/ground-truth/benchmark/livox_mid-360/loop/raw_data.bag' -o "$PWD/run/reproduce_assets/loop_reference.bag" && /usr/bin/python3 "$D/public_inputs.py" loop_independent "$PWD/run/reproduce_assets"

    cd /home/jian/p64_r3_q11_r5_t11_ws && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && for W in turn east west; do "$D/run_matrix.sh" "$PWD/run/reproduce_build/causal" "$PWD/run/reproduce_assets" "$PWD/run/reproduce_evaluation" "$W"; done && "$D/run_matrix.sh" "$PWD/run/reproduce_build/causal" "$PWD/run/reproduce_assets" "$PWD/run/reproduce_evaluation" loop_independent normal

    cd /home/jian/p64_r3_q11_r5_t11_ws && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && R=/home/jian/p64_r3_q11_r5_ws && for X in 0 1.9; do T11_WARMUP=12 "$D/run_case.sh" "$PWD/run/reproduce_build/causal" "$R/run/t3_strong_fine/window_1347" "$PWD/run/fusion_timing/$X" "$R/run/corridor_complete/ndt_map_v015.pcd" "$R/run/t3_strong_fine/tiles/tile1350.pcd" T10 X "$X"; done

    cd /home/jian/p64_r3_q11_r5_t11_ws && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && R=/home/jian/p64_r3_q11_r5_ws && python3 "$D/memory_equivalence_control.py" "$PWD/run/reproduce_build/causal" "$R/run/t3_strong_fine/window_1347" "$PWD/run/fusion_memfd_reproduce" "$R/run/corridor_complete/ndt_map_v015.pcd" "$R/run/t3_strong_fine/tiles/tile1350.pcd" "$PWD/run/fusion_timing/1.9"

    cd /home/jian/p64_r3_q11_r5_t11_ws && D="$PWD/docs/p64_r3_q11_r5_t11_independent_system_evaluation" && OPENBLAS_NUM_THREADS=1 python3 "$D/evaluate.py" "$PWD/run/reproduce_assets" "$PWD/run/reproduce_evaluation" "$D" && OPENBLAS_NUM_THREADS=1 python3 "$D/figures.py" "$D"

ROS1 的完整构建、传输开关和无 GUI 实测命令见 ROS1_REPLAY.md。独立窗口有并行消融，墙钟反映本机当时的计算争用。资产给出官方范围校验和先验合同，不重复提交原始录包。
