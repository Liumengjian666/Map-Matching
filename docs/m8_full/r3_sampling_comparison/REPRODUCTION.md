# Reproduction record

## Frozen sampling comparison

The R3 experiment uses the frozen experiment base `d219e7ed68d3945e7f9c43cdf9e43b2c3dc91b3e` and runner SHA-256 `418baccb863ad646b4e79c3705c79079ea85ee0c813e105e16c65fac192d1dc1`. Complete input/map/reference/runner receipts are included in `INPUT_MANIFEST.csv` and `source_receipts/`. The seven arms are run serially by the same harness; `M8_INPUT_WAIT_S=0`, `OMP_NUM_THREADS=1`, and `OPENBLAS_NUM_THREADS=1`. RMS uses the frozen `M8_RMS_LAMBDA=0.00110413833`. M1 and random use a fixed 50% point budget; random seeds are 7, 19 and 31. Voxel uses one fixed binning pass.

IILABS is inherited from the prior M8-R2 seven-arm run, not rerun. It is a known-start, OptiTrack-conditioned exposed evaluation, not a blind test.

Run the two complete R3 suites serially from `/home/jian/m8_full_ws`:

```bash
bash docs/m8_full/run_sampling_suite.sh FusionPortable /home/jian/m8_full_ws/run/fp_complete /home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd /home/jian/p64_r3_q11_r5_ws/run/assets/official_corridor_day.txt /media/jian/HIKVISION/M8_R3_FusionPortable
```

```bash
bash docs/m8_full/run_sampling_suite.sh Boreas /media/jian/HIKVISION/M8_Boreas_Full/replay /media/jian/HIKVISION/M8_Boreas_Full/replay/map.pcd /home/jian/m8_supplement_ws/run/asset_probes/boreas-2021-04-08-12-44_lidar_poses.csv /media/jian/HIKVISION/M8_R3_Boreas
```

The scripts reject source-manifest changes, wrong scan count, incomplete trajectory output, and nonzero exits. The metrics evaluator reads the reference offline; the online runner does not receive reference poses and does not reset or post-align trajectories.

Recompile the aggregate table/figure and timing table with these single-line commands:

```bash
python3 docs/m8_full/compile_r3_results.py --fp-root /media/jian/HIKVISION/M8_R3_FusionPortable --boreas-root /media/jian/HIKVISION/M8_R3_Boreas --iilabs-csv /home/jian/m8_full_ws/docs/m8_supplement/COMPARATIVE_RESULTS.csv --output-dir /home/jian/m8_full_ws/docs/m8_full/r3_sampling_comparison
```

```bash
python3 docs/m8_full/compile_r3_runtime.py --results /home/jian/m8_full_ws/docs/m8_full/r3_sampling_comparison/FULL_SAMPLING_RESULTS.csv --fp-phases /home/jian/m8_full_ws/docs/m8_full/r3_sampling_comparison/FUSIONPORTABLE_RUNTIME_PHASES.csv --boreas-phases /home/jian/m8_full_ws/docs/m8_full/r3_sampling_comparison/BOREAS_RUNTIME_PHASES.csv --iilabs /home/jian/m8_full_ws/docs/m8_supplement/COMPARATIVE_RESULTS.csv --output /home/jian/m8_full_ws/docs/m8_full/r3_sampling_comparison/RUNTIME_RESULTS.csv
```

`FIXED_PROBE_CONTEXT.csv` documents the twelve preregistered same-state probes and the per-frame receipt source. Full compressed trajectories are under `trajectories/`; per-arm raw metrics and SHA receipts are under `source_receipts/`. Primary metrics use complete sequences, including all Boreas scans after 908 s.

## Newer College Short asset and conditional NDT run

The five named official archives were present on the mounted HIKVISION volume. Their byte sizes, local SHA-256 values and ZIP CRC results are in `NCD_ARCHIVE_SHA256.csv`. The validated extraction has 15,301 unique scan stamps (15,302 PCD files including one duplicate timestamp), 1,530.0 s coverage, Ouster point-time fields and the complete Ouster IMU CSV. The existing official Leica map is frozen and is independent of these test scans. The official registered reference is map-related and is used only offline.

The only accepted frame contract for this diagnostic run is the explicitly **conditional Base-axis interpretation** recorded in `NCD_ASSET_STATUS.md`; no per-trajectory alignment is applied. The first registered pose is used once as an Oracle start pose. Subsequent reference samples are never sent to the online nodes. The run is a conditional known-start localization evaluation, not blind initialization or independent ground truth.

The source build was isolated on the HIKVISION volume to avoid the unrelated missing `super_lio` package in the full research workspace. It compiled only the existing sequence publisher, NDT node and EKF node. A temporary ROS1 message-only compatibility package used the official Livox `CustomPoint`/`CustomMsg` schema because the main node compiles an unused custom-message callback. No source under `/home/jian/livox_ws/dog_visual_loc_ws` was touched. Single-line commands used:

```bash
source /opt/ros/noetic/setup.bash && cd '/media/jian/HIKVISION/paper rosbag/NewerCollege/.m8_r3_catkin_ws' && catkin_make -DCATKIN_ENABLE_TESTING=OFF -j2 newer_college_sequence_publisher dog_prior_map_ndt_node_cpp dog_prior_map_ekf_node_cpp
```

```bash
source /opt/ros/noetic/setup.bash && source '/media/jian/HIKVISION/paper rosbag/NewerCollege/.m8_r3_catkin_ws/devel/setup.bash' && ROS_HOME='/media/jian/HIKVISION/paper rosbag/NewerCollege/.m8_r3_ros_home' ROS_LOG_DIR='/media/jian/HIKVISION/paper rosbag/NewerCollege/.m8_r3_ros_home/log' OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 roslaunch dog_prior_map_localization newer_college_300frame.launch scan_count:=15301 output_dir:='/media/jian/HIKVISION/paper rosbag/NewerCollege/.m8_r3_full_native_ndt' scan_ack_timeout_sec:=120.0 rviz:=false
```

This backpressured publisher sends the complete scan order and IMU stream, waits for each scan's NDT diagnostic acknowledgement and EKF/NDT IMU watermarks, and stops on a timestamp/order/ack failure. It does not use subsequent GT for online pose updates. The launch profile uses the frozen P41 map/configuration and P44 conditional Base Oracle start profile. The full run outcome and per-frame receipts are recorded in `NCD_ASSET_STATUS.md` and the appended run artifacts there.

After the final `P44 complete: published=15301 acknowledged=15301` log line, the sequence publisher exits while ROS nodes remain idle; send Ctrl-C to the roslaunch terminal to stop those idle nodes. The output files are complete before shutdown, and the frozen hashes and counts must still be checked before evaluation.

After the NCD full run has completed, freeze its outputs before any offline reference evaluation, then run the evaluator. These commands are separate and single-line so the runtime output cannot silently change during scoring:

```bash
cd '/media/jian/HIKVISION/paper rosbag/NewerCollege/.m8_r3_full_native_ndt' && sha256sum localization_trajectory.csv publisher_receipts.csv ndt_diagnostics.csv > results_frozen.sha256
```

```bash
python3 /home/jian/m8_full_ws/docs/m8_full/r3_sampling_comparison/evaluate_ncd_full_run.py --run-dir '/media/jian/HIKVISION/paper rosbag/NewerCollege/.m8_r3_full_native_ndt' --gt '/media/jian/HIKVISION/paper rosbag/NewerCollege/01_short_experiment/ground_truth/registered_poses.csv' --frame-manifest /home/jian/m8_full_ws/docs/p43_newer_college_gt_base_frame/input_manifest.json --output-dir /home/jian/m8_full_ws/docs/m8_full/r3_sampling_comparison
```

The evaluator refuses to score a partial run, verifies the frozen runtime output hashes and P43 reference checksum, applies the conditional Base frame chain without alignment, and emits full-run position/orientation error, one-second relative-pose error, severe-event, and causal replay throughput summaries. `NDT` and `EKF_CORRECTED` are reported separately. The registered poses remain a map-related conditional reference, not independent ground truth.
