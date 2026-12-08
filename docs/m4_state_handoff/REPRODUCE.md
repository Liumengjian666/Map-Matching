# 复现命令

下面使用本机原资产路径。准备 upstream 源码并应用冻结图载入、状态导出补丁。分支只包含研究代码，地图和 bag 仍由原归档路径读取。

```bash
cd /home/jian/m4_handoff_ws && mkdir -p run/short run/tracker/hdl_localization && git clone https://github.com/ethz-asl/BIEVR-LIO.git run/BIEVR && git -C run/BIEVR checkout --detach ccb78282786c3e191e7bb8a8069f751b42ef759e && git -C run/BIEVR apply --unidiff-zero "$PWD/docs/m4_shield1_continuous/frozen_map_import.patch" && git -C run/BIEVR apply --unidiff-zero "$PWD/docs/m4_state_handoff/author_handoff.patch"
cd /home/jian/m4_handoff_ws && cp /home/jian/m3_r2_ws/run/adapter/hdl_localization/pose_estimator.hpp run/tracker/hdl_localization/ && patch run/tracker/hdl_localization/pose_estimator.hpp docs/m4_state_handoff/tracker_api.patch && bash docs/m4_state_handoff/build.sh author && bash docs/m4_state_handoff/build.sh ukf
cd /home/jian/m4_handoff_ws && /usr/bin/time -v -o run/short/W1_resources.txt run/author_handoff /home/jian/shield1_mechanism_ws/run/fixed/prior_bievr_observed.bin /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/shield1_mechanism_ws/run/prefix/capture.bin run/short -- --sensor_config_file docs/m4_state_handoff/author_sensor.yaml --params_file docs/m4_state_handoff/author_params.yaml --bag /home/jian/shield1_mechanism_ws/run/shield1_cached.bag
cd /home/jian/m4_handoff_ws && LD_LIBRARY_PATH=/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-} run/ukf_handoff /home/jian/shield1_mechanism_ws/run/shield1_cached.bag /home/jian/shield1_mechanism_ws/run/fixed/prior_ndt_15cm.pcd /home/jian/shield1_mechanism_ws/run/fixed/prior_bievr_observed.bin /home/jian/m4_shield1_ws/run/centroids.bin run/short/handoff.txt run/short/W2 F 200 8
cd /home/jian/m4_handoff_ws && python3 docs/m4_state_handoff/evaluate.py docs/m4_shield1_continuous docs/m4_state_handoff/FROZEN_REFERENCE_PAIRS.csv /home/jian/shield1_mechanism_ws/docs/shield1_mechanism/FROZEN_MAP_RECEIPT.csv /home/jian/shield1_mechanism_ws/docs/shield1_mechanism/FROZEN_REFERENCE_TRANSFORM.json run/short docs/m4_state_handoff --raw-ref /home/jian/p64_r3_q11_r5_t12_ws/run/assets/Shield_tunnel1.txt
```

仅在 W1/W2 均通过后执行完整返程。运行使用已归档构建依赖 `libbievr_lio.so` 和 `tracker.o`，依赖安装过程见上一阶段源码。

```bash
cd /home/jian/m4_handoff_ws && mkdir -p run/full && LD_LIBRARY_PATH=/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-} /usr/bin/time -v -o run/full/PROCESS_RESOURCES.txt run/ukf_handoff /home/jian/shield1_mechanism_ws/run/shield1_cached.bag /home/jian/shield1_mechanism_ws/run/fixed/prior_ndt_15cm.pcd /home/jian/shield1_mechanism_ws/run/fixed/prior_bievr_observed.bin /home/jian/m4_shield1_ws/run/centroids.bin run/short/handoff.txt run/full ABF 0 8
cd /home/jian/m4_handoff_ws && python3 docs/m4_state_handoff/continuous_evaluate.py run/full docs/m4_state_handoff docs/m4_state_handoff/FROZEN_REFERENCE_PAIRS.csv /home/jian/shield1_mechanism_ws/docs/shield1_mechanism/FROZEN_REFERENCE_TRANSFORM.json /home/jian/shield1_mechanism_ws/docs/shield1_mechanism/FROZEN_MAP_RECEIPT.csv
```
