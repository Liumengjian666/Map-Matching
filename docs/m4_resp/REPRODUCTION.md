# 原机复核

研究树 /home/jian/m4_resp_ws，research/m4-responsibility。依赖第64节m4_deskew_ws、m4_geo_ws和m7_radix_ws的原机生成文件及原编译环境，见[数据及点时合同](../m4_deskew/REPRODUCTION.md)。仅在新空工作树复建。初次并行准备时提前链接遇驱动对象尚未生成，正式build.sh按序完成，已哈希校验。

    cd /home/jian/m4_resp_ws/docs/m4_resp
    bash build.sh
    sha256sum -c BUILD.sha256
    python3 -Bu run.py >../../run/serial.log 2>&1
    python3 -B score.py
    python3 -B boundary.py

固定模式读取原Full的zero矩阵，实际预测及后验逐帧精确比对，六帧重新配准但不反馈。固定frames.csv表头沿用连续驱动，实际字段为帧号、时标、点数、迭代数、命中数、16个行优先终值元素。连续无回放变量，点时、源点数、起始状态及前20帧烟测矩阵核验。线程环境1，内部8分块。仅Linear为本次新增正式运行。score.py引用冻结measure及原始历史目录，首次仅链接目录遗漏同名.time文件，补齐历史计时文件链接后只重算离线评价。未重复算法。archive含所有时序及新臂三矩阵，RECEIPTS.txt.gz含运行凭据。BOUNDARY两行使用同一Linear首次事件起点与首拒之前共有时间前缀，H0c行时间指对照时刻，并非H0c发生事件。计时为跨批记录，核心扣PCD加载，含点时、补偿、配准、终检与校正。
