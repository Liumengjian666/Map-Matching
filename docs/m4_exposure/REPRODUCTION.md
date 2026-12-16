# 复核
在本分支 docs/m4_exposure 下运行。预注册、实现本机提交分别 e54e0acde、151d2687b，远端以提交树及 git log 为准。Python 3、Matplotlib。输入哈希见 results.json。第一条命令只生成资格表、统计与图，不读取任何参考字段。第二条可选，需本机原驱动输出，独立用二分查找复核分段。

`python3 qualify.py`

`python3 check.py /home/jian/m4_deskew_ws/run/full`

继承[原文及源码映射](../m4_geo/LITERATURE_AND_SOURCE_MAPPING.md)、[第63节接口](../m4_deskew/REPRODUCTION.md)。没有新匹配器或时延测量。选帧器以整数纳秒划界，末帧归最后一段，索引为原驱动编号，不跨段补齐。
