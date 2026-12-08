# 复现

原版 RMS 使用作者 MIT 提交。其算法部分由脚本原样提取，移除 ROS nodelet 包装，并复用冻结 M1-R1 replay 构建产物。以归档的公开网址和 SHA 校验下载。依赖和位置沿用公共数据研发工作区。

```bash
git clone https://github.com/ctu-mrs/RMS.git /home/jian/m8_rms_upstream && git -C /home/jian/m8_rms_upstream checkout d9a01440ff27f16dbd246819014b70e9ebfd2538
cd /home/jian/m8_final_ws && mkdir -p run/data && curl -fL --max-time 600 https://open-datasets.inesctec.pt/Aja94l1j/benchmark/livox_mid-360/livox_slippage_2025-02-05-16-25-36.bag -o run/data/scan.bag && curl -fL --max-time 45 https://open-datasets.inesctec.pt/Aja94l1j/ground-truth/benchmark/livox_mid-360/slippage/raw_data.bag -o run/data/ref.bag
cd /home/jian/m8_final_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/m8_final/prepare_inputs.py run/data/scan.bag run/slippage
cd /home/jian/m8_final_ws && bash docs/m8_final/build.sh && bash docs/m8_final/run_matrix.sh
cd /home/jian/m8_final_ws && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/m8_final/evaluate.py "$PWD" && /usr/bin/python3 docs/m8_final/inherited_evidence.py "$PWD"
```

实际下载使用 32 MB 以内的 HTTP Range 段，证据见 DATA_DOWNLOAD_RECEIPT.json。固定先验地图 SHA 可与 Slippage 合同对比。A/M1/三随机/一次体素/RMS 串行；probe 在核心计时结束之后另执行。复现同一起始失败需保留冻结诊断协议。RMS 计时包含 KDTree、GFH、直方图、提取；M1 额外 DIRECT7 查询独立记录但亦含在选点耗时，原生 NDT 内部查询含在统一求解器计时。冷启动、磁盘读入和原跟踪输出保留；没有新建 ROS 实时实验。
