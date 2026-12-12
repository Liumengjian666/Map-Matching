# Map-Matching 科研执行协议

新科研任务、压缩恢复、换模型和跨会话时，先在仓库根目录运行 python3 docs/workflow/resume.py，再读 docs/workflow/EXECUTION_WORKFLOW.md。脚本只读取规划和检查点，不执行实验。如果只读沙箱无法联网，由主会话核验官方分支 SHA 后提供本地快照，离线报告须标明限制。规则核验标记为 PLAN-FIRST-45。

唯一规划为 Liumengjian666/Map-Matching 的 research/current-innovation-plan 分支 docs/current_innovation/RESEARCH_PLAN.md。核对最新决定、永久原则、原主线和当前授权。历史 NEXT 遇到后续完成记录即失效。不得凭旧任务名重跑。读取最新章节及相关资产，提取已完成、唯一 NEXT、冻结对象、正负结果、阻塞和授权，核对检查点。无批准的新实验则停止在验收边界。

主线为轻量级退化感知自适应多分辨率 NDT 先验地图定位。SCI 中科院三区及以上，至少三个经典公开数据集完整验证，ROS1 原速 10 Hz，Jetson Orin Nano 实机。不得改动 /home/jian/livox_ws/dog_visual_loc_ws，不删除原数据、冻结图、规划、历史证据和负结果。不得改变验收门槛、用测试误差调参或扩大授权。禁止把离线吞吐当作实时或实机验收。

按已批准范围连续执行至预注册停止条件。阶段切换、长作业开始及结束、修正和退出前写检查点。先查在跑进程与已归档输出。只有用户明确要求且环境允许才委派子代理，计时必须独占串行。仅提交任务相关文件并回读远端。遵守子目录更具体的规则。
