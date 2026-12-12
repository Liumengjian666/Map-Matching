# 阶段检查点

将以下结构填入工作区外的本地 JSON，示例仅用于理解字段。每个长作业记录 PID、输出目录、配置和最后完整时标。在任务边界由主执行方单写，更新前另存上一任务快照。

```json
{
  "task": "任务编号",
  "plan_sha": "已回读的规划分支提交",
  "git_sha": "科研代码或结果提交",
  "completed": [],
  "active": "WAIT_REVIEW",
  "inputs": ["地图、扫描来源、配置与校验和"],
  "results": "指标、正负结论及资产路径",
  "remaining": "当前唯一获准步骤或等待验收",
  "failure": "根因或未知",
  "fixes": "已用次数/授权次数",
  "next_command": "git status --short --branch"
}
```

从仓库根保存与读取。脚本使用临时文件和原子替换，目标仅本机同一 Git 仓库的 worktree 共享。保存前核实内容，不保存令牌。模型切换后重复读取，人工核实下一条命令的授权和前置条件，禁止自动执行任意字符串。

```bash
python3 docs/workflow/resume.py --save "$HOME/.codex/research-checkpoint.json"
python3 docs/workflow/resume.py
```
