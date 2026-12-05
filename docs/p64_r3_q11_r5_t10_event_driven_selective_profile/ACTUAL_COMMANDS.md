# 复现命令

    cd /home/jian/p64_r3_q11_r5_t10_ws && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && "$D/build.sh" "$PWD/run/reproduce"

    cd /home/jian/p64_r3_q11_r5_t10_ws && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && for GROUP in baseline trigger profiles screen; do "$D/run_matrix.sh" "$PWD/run/reproduce/causal" "$PWD/run/reproduce_matrix" "$GROUP"; done

    cd /home/jian/p64_r3_q11_r5_t10_ws && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && for ARM in E0 T10; do for SHIFT in 0 1.9 -1.9; do "$D/replay.sh" "$PWD/run/reproduce/causal" "$PWD/run/reproduce_matrix/transfer/$ARM/$SHIFT" transfer "$ARM" "$SHIFT"; done; done

    cd /home/jian/p64_r3_q11_r5_t10_ws && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && for SHIFT in 0 1.9 -1.9; do "$D/replay.sh" "$PWD/run/reproduce/causal" "$PWD/run/reproduce_matrix/development/T10/$SHIFT" development T10 "$SHIFT"; done

    cd /home/jian/p64_r3_q11_r5_t10_ws && source /opt/ros/noetic/setup.bash && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && /usr/bin/python3 "$D/fetch_public_window.py" "$PWD/run/reproduce_natural" && /usr/bin/python3 "$D/natural_screen.py" prepare "$PWD/run/reproduce_natural/natural_qualification.bag" "$PWD/run/reproduce_natural/input"

    cd /home/jian/p64_r3_q11_r5_t10_ws && source /opt/ros/noetic/setup.bash && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && MAP=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/nav_a_diff_prior_voxel0p15.pcd && env T9_VARIANT=D0 T10_LIGHT_DIAGNOSTICS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 "$PWD/run/reproduce/causal" "$PWD/run/reproduce_natural/input" "$MAP" "$PWD/run/reproduce_natural/native" T5_A -1 8 S3 "$MAP" && /usr/bin/python3 "$D/natural_screen.py" evaluate "$PWD/run/reproduce_natural/native/trajectory.csv" "$D/NATURAL_BASELINE_RESULTS.csv"

    cd /home/jian/p64_r3_q11_r5_t10_ws && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && "$D/ros_smoke.sh" "$PWD/run/reproduce/causal" T10 1.0 "$PWD/run/reproduce_ros/raw_rate/T10" 11614

    cd /home/jian/p64_r3_q11_r5_t10_ws && D="$PWD/docs/p64_r3_q11_r5_t10_event_driven_selective_profile" && python3 "$D/collect.py" "$PWD/run/reproduce_matrix" "$D" && python3 "$D/ros_metrics.py" "$PWD/run/reproduce_ros" "$D"

开发期多组消融并行，paired_normal 另顺序重测。ROS1 端到端计时独立归档。构建依赖现场已有历史科研工作区和 ROS1/C++ 库。原始公开包不随 Git 提交，提供出处、时间范围、官方字节分块校验及结果校验。
