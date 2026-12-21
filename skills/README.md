# Skills

给编码 agent 和贡献者用的任务指南，格式与 star-nav 的 `skills/` 相同：一个文件夹，里面有 `SKILL.md`（任务是什么、步骤、每一步用哪条命令的输出判断完成）和这些步骤要跑的脚本。
`.claude/skills` 链接到这里；当普通文档读也不需要任何工具。

| Skill | 任务 |
|---|---|
| [sequence-eval](sequence-eval/SKILL.md) | 在一条序列上跑一个方法并评测，判断结果是否可信 |

计划中的指南见 [docs/design.md](../docs/design.md#agent-和规则)。

新增一个 skill：在这里加一个文件夹，在上表加一行。遵守 [AGENTS.md](../AGENTS.md)；skill 只测量和报告，不放宽检查。
