# 复现

2026-12-25，规划e4fdf1a6c，分支research/m4-normal-ablation，基点92e317cc2，工作树/home/jian/m4_height_ctrl_ws。远端预注册54f34a409，代码faa546a22。使用研究机第64节m4_deskew_ws和第90节m4_open_ws已有输入与编译依赖，详见[父实验](../m4_open/REPRODUCTION.md)。两组均为已接触同日独立测次、已知首姿，融合参考有限，不能外推至独立绝对真值。无下载、无建图更新或后验对齐。首姿之后参考仅评分读取。原始数据受原许可约束。

在新空运行树docs/m4_normal下执行。第一条为取得归档后校验，后续命令仅供独立复现，不覆盖现有实验。原始地图grid.csv核对第90节哈希，不重复上传。

    sha256sum -c ARCHIVE.sha256
    mkdir -p ../../run
    bash build.sh >../../run/build.log 2>&1
    cmp kernel.cpp ../../run/build/kernel.cpp
    sha256sum -c BUILD.sha256
    python3 -Bu run.py fixed smoke >../../run/test.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py

进程串行，默认1线程，内部8分块。固定态关开消融，首20帧及正式各只跑Flat，先东后西。Gate真实输出、A和H0c读取../m4_open/archive。固定态用第64节全点因果起点，连续独立递推。评价按第90节建图轴与本地1秒相对平移、60毫秒容差，严重为超过0.5米持续至少1秒，相邻超过0.2秒切断。成本取每帧总耗时扣点云加载，跨批仅作筛查。新增消融臂含额外中心读取与计数，不能据此宣称真实臂更快。

archive保存新臂逐帧轨迹、偏移分布、预测配准后验三矩阵，RECEIPTS.txt.gz含日志、时标、分支与固定态记录。GATES用真实Gate除以Flat再减一。OVERLAP单列共同开关，未排除不同状态。参考区间按原生A的209帧事件标记，仅离线评分。
远端评分eec506665，数据c87bc91c5。
