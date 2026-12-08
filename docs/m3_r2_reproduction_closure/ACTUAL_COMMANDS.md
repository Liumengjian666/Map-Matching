# 复现命令

在独立工作区根目录运行。作者依赖是 ROS1 Noetic、Livox CustomMsg 及已有 Ceres 2.2 构建。脚本中的绝对路径记录本次工作站的实际历史依赖，使用不同机器时需指向同版本构建。

```bash
docs/m3_r2_reproduction_closure/run_original.sh /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag run/author_shield gamma 11677
python3 docs/m3_r2_reproduction_closure/evaluate_evo.py run/author_shield/trajectory.tum /home/jian/p64_r3_q11_r5_t12_ws/run/assets/Shield_tunnel1.txt 5427 run/shield_geode_toolkit_imu.json --origin geode_toolkit_imu
python3 docs/m3_r2_reproduction_closure/evaluate_evo.py run/author_shield/trajectory.tum /home/jian/p64_r3_q11_r5_t12_ws/run/assets/Shield_tunnel1.txt 5427 run/shield_geode_toolkit_lidar.json --origin geode_toolkit_lidar
python3 docs/m3_r2_reproduction_closure/evaluate_evo.py run/author_shield/trajectory.tum /home/jian/p64_r3_q11_r5_t12_ws/run/assets/Shield_tunnel1.txt 5427 run/shield_geode_native.json --origin geode_native
LD_LIBRARY_PATH=/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-} python3 docs/m3_r2_reproduction_closure/shield_visualize.py run/author_shield run/mid_snapshot docs/m3_r2_reproduction_closure
python3 docs/m3_r2_reproduction_closure/fetch_ranges.py 'https://libdrive.ethz.ch/public.php/dav/files/TaWP9QcSnR2Pz9Z/katzensee_d/2023-08-21-10-29-20-katzensee_d.bag' run/katzensee_d.bag 5401781657 --workers 20
```
