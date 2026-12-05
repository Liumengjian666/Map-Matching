# 可复现的运行命令

T8 树继承 T7 远端提交 `85e1a02b9a83eed1c5aba7a7a72402af747a3d54`。独立构建读既有 T7 生成源码和公共数据。从先验图、真实 LiDAR 和 IMU 重跑冻结 A/D。细粒度计时使用当前 Linux x86 恒速 TSC，绑在首个可用 CPU，过程开始校准 TSC 时间比例和读表开销。

~~~bash
cd /home/jian/p64_r3_q11_r5_t8_ws && d=docs/p64_r3_q11_r5_t8_lightweight_multi_resolution_recovery && mkdir -p run/t8_profile && bash "$d/build_profile.sh" run/t8_profile/bin
cd /home/jian/p64_r3_q11_r5_t8_ws && d=docs/p64_r3_q11_r5_t8_lightweight_multi_resolution_recovery && cpu=$(awk '/Cpus_allowed_list/ {split($2,a,/[-,]/);print a[1]}' /proc/self/status) && taskset -c "$cpu" bash "$d/run_profile.sh" run/t8_profile
cd /home/jian/p64_r3_q11_r5_t8_ws && d=docs/p64_r3_q11_r5_t8_lightweight_multi_resolution_recovery && python3 "$d/collect.py" run/t8_profile "$d" /home/jian/p64_r3_q11_r5_ws
cd /home/jian/p64_r3_q11_r5_t8_ws && b=research/p64-r3-q11-r5-t8-lightweight-multi-resolution-recovery && git fetch --no-tags origin "refs/heads/$b:refs/remotes/origin/$b" && git ls-remote --exit-code --heads origin "refs/heads/$b" && git diff --exit-code HEAD "origin/$b" && git show -s --format='%H %T %P' "origin/$b"
~~~
