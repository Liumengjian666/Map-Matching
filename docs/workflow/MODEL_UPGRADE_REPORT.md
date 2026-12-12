# 2026-12-12 执行环境验收

|项目|核验结果|
|---|---|
|终端|系统 npm /usr/bin/codex 0.159.2 保留。官方 npm latest 核对为 0.177.3，独立安装于 ~/.local/opt/codex-0.177.3，用户 PATH 优先 ~/.local/bin/codex。版本及 ChatGPT 登录通过。|
|既有线程|本机线程数据库按当前线程 ID 读取 gpt-6.3-astra、medium、线程登记版本 0.172.0。运行中应用服务可执行路径为 0.177.3。未替换活动进程。|
|新会话|普通 exec 读到 Astra medium，因项目未信任跳过项目 TOML。专属入口显式指定 gpt-6.3-astra 和 xhigh，使用 OpenAI 提供方和 ChatGPT 登录，移除测试进程的 API key 环境变量，read-only、on-request，实际请求成功退出。新会话返回 AGENTS 核验标记、V2.20、64,716 帧、D FAIL、WAIT_REVIEW。项目配置独立自动生效仍受信任限制。|
|VS Code|openai.chatgpt 26.51123.101703，内置 CLI 0.173.0-alpha.4.1。扩展未替换，IDE 新会话独立验收 BLOCKED。终端升级不替代扩展。|
|工具|CLI 无自定义 MCP server，无本地自定义 agents 或 automations 目录。当前应用 GitHub 连接可用。openai-docs 官方手册助手通过，另有七个用户技能及系统技能，未逐个运行。multi_agent_v2 可用但关闭，未开启自动委派或调度。|
|兼容性|C++17 小程序编译执行、Python NumPy/pandas/SciPy、ROS Noetic roscpp 包和 rospy/rosbag 导入通过。未执行 ROS 实时或 Orin 验收。|
|科研保护|未发现 M4-R6 运行器。旧工作区 31 个归档文件 SHA-256 复核通过，跟踪源码无差异，远端结果提交 cdf52dd3d974f7e4c1780359ad2a9804ea735de0。没有写数据集或地图，未对所有外盘原始数据做全量哈希。唯一规划 e706066 版本 V2.20 第45节已经关闭 M4-R6，等待验收。|

## 使用与权限

用户配置及空的用户 AGENTS 保留原样。项目增加模型和推理强度两项，未增加信任、沙箱、审批、服务商、付费 API 或访问权限设置。科研默认使用 map-codex。交互时可用 /model 选择同模型 max 做关键推导，普通整理选 medium 或 low，结束后复核 /status。目录列出 max 与 persistent，不代表每个界面均可实际启用。Persistent 未启用，未做长时权限实测。依官方说明，支持的桌面端在 Settings → General 开启 Persistent mode 后选择 Astra 和 ∞。可能增加用量，启用时强度固定。Responses API 另有独立机制。本项目只迁移执行入口，无 API 调用代码需修改。

[版本要求](https://help.openai.com/en/articles/20001275-chatgpt-work-and-codex) · [稳定版记录](https://learn.chatgpt.com/docs/changelog) · [模型](https://developers.openai.com/api/docs/models/gpt-6.3-astra) · [迁移指南](https://developers.openai.com/api/docs/guides/latest-model) · [项目配置](https://learn.chatgpt.com/docs/config-file/config-reference) · [长任务](https://learn.chatgpt.com/docs/long-running-work)

## 回退

旧 CLI 可直接运行 /usr/bin/codex。旧科研工作树和用户配置均未替换。原配置、空 AGENTS、旧版本记录与本地测试日志备份于 ~/.codex/workflow-backup.j8LLU9，未提交。回退时使用原工作区，按需执行以下仅撤销本次软链接的命令。无需删除软件包或覆盖后续配置。项目仓库需要回退时，对工作流专属提交做 git revert，保留所有实验提交。

```bash
test "$(readlink "$HOME/.local/bin/map-codex")" = "$HOME/map_workflow_ws/docs/workflow/start" && unlink "$HOME/.local/bin/map-codex"
test "$(readlink "$HOME/.local/bin/codex")" = "$HOME/.local/opt/codex-0.177.3/bin/codex" && unlink "$HOME/.local/bin/codex"
hash -r && /usr/bin/codex --version
```
