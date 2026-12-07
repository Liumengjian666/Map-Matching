# 复现命令

```bash
cd /home/jian/m3_r2_ws/run && git clone https://github.com/ethz-asl/BIEVR-LIO && git -C BIEVR-LIO checkout --detach ccb78282786c3e191e7bb8a8069f751b42ef759e
cd /home/jian/m3_r2_ws/run && git clone --depth 1 --branch 2.2.0 https://github.com/ceres-solver/ceres-solver.git ceres && cmake -S ceres -B build_ceres -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/ceres_install" -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF -DBUILD_SHARED_LIBS=ON -DUSE_CUDA=OFF && cmake --build build_ceres --parallel 6 && cmake --install build_ceres
cd /home/jian/m3_r2_ws/run && source /opt/ros/noetic/setup.bash && export CMAKE_PREFIX_PATH="$PWD/bievr_install:$PWD/ceres_install:$CMAKE_PREFIX_PATH" && cmake -S BIEVR-LIO/BIEVR -B build_bievr -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/bievr_install" && cmake --build build_bievr --parallel 4 && cmake --install build_bievr && cmake -S BIEVR-LIO/interfaces/ros_common -B build_common -G Ninja -DCMAKE_INSTALL_PREFIX="$PWD/bievr_install" && cmake --build build_common && cmake --install build_common && cmake -S BIEVR-LIO/interfaces/ros1 -B build_ros1 -G Ninja -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 && cmake --build build_ros1 --parallel 3
cd /home/jian/m3_r2_ws && docs/m3_r2_literature_driven/run_author.sh /home/jian/p64_r3_q11_r5_t12_ws/run/assets/tunnel_d.bag run/author_enwide
cd /home/jian/m3_r2_ws && python3 docs/m3_r2_literature_driven/analyze_author.py run/author_enwide /home/jian/p64_r3_q11_r5_t12_ws/run/assets/gt-tunnel_d.csv
cd /home/jian/m3_r2_ws && source /opt/ros/noetic/setup.bash && OPENBLAS_NUM_THREADS=1 /usr/bin/python3 docs/m3_r2_literature_driven/prepare_inputs.py /home/jian /home/jian/m3_r1_ws run/fixed_assets
cd /home/jian/m3_r2_ws && python3 docs/m3_r2_literature_driven/build_adapter.py /home/jian/m3_r1_ws/run/build_verified "$PWD/run" "$PWD/run/verified"
cd /home/jian/m3_r2_ws && docs/m3_r2_literature_driven/run_fixed.sh run/fixed
cd /home/jian/m3_r2_ws && docs/m3_r2_literature_driven/run_ros.sh run/ros_check 1
cd /home/jian/m3_r2_ws && python3 docs/m3_r2_literature_driven/analyze_fixed.py "$PWD" /home/jian/m3_r1_ws
```

原文 PDF 本地哈希为 BIEVR v2 ee995bb2946da562a348e1260459fe7194e96546b69bd66c7210a6242c2bcbfd，DeCOD v1 b9ea633ca4d2d85d095bc503122045b8a973f206ac82618310a7ed2da41cfee0。
