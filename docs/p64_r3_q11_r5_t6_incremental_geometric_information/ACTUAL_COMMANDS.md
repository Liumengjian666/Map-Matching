# 实际复现命令

以下为独立研究工作区中的单行入口。沿用 T5 已冻结依赖、完整走廊压缩资产、Leica 先验和历史原生轨迹。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && export T6=docs/p64_r3_q11_r5_t6_incremental_geometric_information && source /opt/ros/noetic/setup.bash && source docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery/common_env.sh && mkdir -p run/t6_incremental && python3 "$T6/numerical.py" "$T6/NUMERICAL_CONTROLS.csv" && python3 -u "$T6/extract.py" "$BAG" run/t2_regional/archive_audit.json "$R5/full_stream/track/trajectory.csv" run/t6_incremental/scans 1350 1800 1980 2160 2485 4215
cd /home/jian/p64_r3_q11_r5_ws && export T6=docs/p64_r3_q11_r5_t6_incremental_geometric_information && source docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery/common_env.sh && python3 "$T6/prepare.py" run/assets/leica/20220222_corridor/merged_scan.pcd "$R5/ndt_map_v015.pcd" "$R5/full_stream/track/trajectory.csv" "$R5/full_stream/visible_geometry.csv" "$R5/full_stream/track/diagnostics.csv" run/t6_incremental/maps 1350 1800 1980 2160 2485 4215
cd /home/jian/p64_r3_q11_r5_ws && bash docs/p64_r3_q11_r5_t6_incremental_geometric_information/build_native.sh /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime run/t6_incremental/native
cd /home/jian/p64_r3_q11_r5_ws && export T6=docs/p64_r3_q11_r5_t6_incremental_geometric_information && bash "$T6/run_frame.sh" 1350 -1.85 && for f in 1800 1980 2160 2485; do bash "$T6/run_frame.sh" "$f" 0 || exit; done && bash "$T6/run_frame.sh" 4215 1.90
cd /home/jian/p64_r3_q11_r5_ws && mkdir -p run/t6_incremental/support && curl -fsSL --max-time 100 'https://open-datasets.inesctec.pt/Aja94l1j/ground-truth/benchmark/livox_mid-360/nav_a_omni/raw_data.bag' -o run/t6_incremental/support/nav_a_omni_mocap.bag && printf '%s\n' '4d2cb85d45765292f3c101d5d3ad39630138c125bc6c6536201fe803d3d49ea1  run/t6_incremental/support/nav_a_omni_mocap.bag' | sha256sum --check
cd /home/jian/p64_r3_q11_r5_ws && export T6=docs/p64_r3_q11_r5_t6_incremental_geometric_information && source /opt/ros/noetic/setup.bash && source docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery/common_env.sh && python3 "$T6/supplement.py" run/t6_incremental/support/nav_a_omni_mocap.bag /home/jian/p64_r3_q8_ws /home/jian/p64_r3_q9_ws /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/MAP_MANIFEST.json "$T6/IILABS_INDEPENDENT_REFERENCE_RESULTS.csv"
cd /home/jian/p64_r3_q11_r5_ws && export T6=docs/p64_r3_q11_r5_t6_incremental_geometric_information && python3 "$T6/collect.py" run/t6_incremental "$T6" && python3 "$T6/figures.py" run/t6_incremental "$T6" && python3 "$T6/render_report.py" "$T6" && python3 "$T6/hash_artifacts.py" "$T6"
~~~

真实运行按解码进度交错启动，开发预检使用旧的未补偿历史扫描。最终报告只汇总同协议补偿产物。等点数体素对照发现候选固定 12 cm 格子可能不足以填满预算后，统一改用接近预算的真实分格代表，并以同规则重算已完成的帧。没有调换候选、地图、其他选点方法或验收门槛。全分辨率本地数据的路径与散列见资产记录。

点云格式中，`*_returns.pcd` 使用运动补偿参考 LiDAR 坐标，`intensity` 存回波 ID。`*_candidate_surfaces.pcd` 使用 Leica 地图坐标，强度 0、1、2、3 分别编码粗 A、粗 B、细 A、细 B。可视 PCD 为确定性空间子样本，全量回波证据另存。

## GitHub 复核

GitHub Git Data 接口写入内容对象、树、提交及研究分支。回读取显式分支引用，核对本地和远端的完整树，不将本地提交身份与 API 提交身份混用。

~~~bash
cd /home/jian/p64_r3_q11_r5_ws && branch=research/p64-r3-q11-r5-t6-incremental-geometric-information && git fetch --no-tags origin "refs/heads/$branch:refs/remotes/origin/$branch" && git ls-remote --exit-code --heads origin "refs/heads/$branch" && git diff --exit-code HEAD "origin/$branch" && git show -s --format='%H %T %P' "origin/$branch"
~~~
