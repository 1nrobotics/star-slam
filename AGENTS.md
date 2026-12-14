# AGENTS.md

star-slam 是一套激光惯性定位系统和它的验证工具。定位算法目前是原样封装的 Voxel-SLAM，FAST-LIO2 作对比，见 [docs/system.md](docs/system.md)。以后可能作为 [star-nav](https://github.com/1nrobotics/star-nav) 的定位部分（[docs/design.md](docs/design.md)，已推迟）。
在这个仓库里工作的编码 agent 和贡献者都按本文件做。写法参照 star-nav 的 `AGENTS.md`。

## 优先级

1. 上游算法只读。我们自己的系统代码在 `ros/star_slam`，可以把上游当库调用，但不改上游文件。
2. 结果可复现、可核对：每个数字都能追到一次运行和一个上游 commit，并和数据集官方脚本对过数。
3. 离线验证用的启动方式和以后给 star-nav 用的是同一套，验证过的就是上机跑的。
4. 小步、可评审的改动，不做大范围重写。

## 仓库规则

- 我们自己的包、节点和启动文件叫 `star_slam`，不沿用上游演示程序的名字（例如 `benchmark_realworld`）。
- 不修改 `third_party/` 里的任何文件。必须改上游时，写成 `patches/<包名>/*.patch`，构建时打上，并在补丁头部和 `docs/licenses.md` 写明原因。
- 上游用固定 commit 的 submodule。没有许可证的上游（官方评测脚本、lightning-lm）不放进仓库，运行时或构建时克隆固定 commit。
- 新增或更换上游、数据集时，更新 `docs/licenses.md`。不要假设整个仓库都是 Apache-2.0：FAST_LIO 和 BALM 是 GPL-2.0。
- 数据、运行结果、视频和其他大文件不进 git。数据和运行结果在 `$STAR_DATA_ROOT`；视频放 release `media` 的附件，文档里用链接。
- 宿主机代码（`star/`）不依赖 ROS。ROS 相关的代码只在 `docker/` 和 `ros/` 下。
- 配置里的每个参数注明来源：`[ds]` 数据集、`[yaml]` 上游默认配置、`[launch]` 上游 launch、`[star]` 本仓库自定。
- 不为了让结果好看而调参或放宽检查。检查的阈值（例如交叉验证的 1 mm）只在说明原因后才改。
- 不确定的地方停下来问，不要猜。尤其是：数据的含义、坐标系和时间基准、评测口径、许可证。

## 工作流程

1. 先读 [README.md](README.md)、[docs/system.md](docs/system.md) 和 [docs/progress.md](docs/progress.md) 的最后几条。
2. 新阶段或大改动：先写计划和核实结果（`docs/` 下），等确认后再写代码。集成 BALM 前先写 `docs/balm_notes.md`。
3. 小步提交。每个工作日结束时在 `docs/progress.md` 记一条：做了什么、结果、没解决的问题。
4. [skills/](skills/README.md) 里有对应任务的指南时照着做；改动影响指南的内容时同步更新指南。
5. 改了评测逻辑：重跑 `star eval`，并在 `docs/results/` 里更新数字，注明是哪次运行。

## 验证要求

- 每次改动：`pytest` 通过。
- 改了 `docker/`、`ros/`、`configs/`、`patches/` 或 submodule：重新 `star build`，并跑 smoke 片段（[skills/sequence-eval](skills/sequence-eval/SKILL.md)），与官方脚本的交叉验证必须是 OK。
- 改了会影响结果的东西（上游 commit、配置、补丁）：重跑两条验收序列，把新旧结果并排写进 `docs/results/`。
- 报告结果时如实写：没跑的写没跑，只跑了一次的写只跑了一次，失败的附日志。
- 视频和图说明来源：是屏幕录像，还是由运行输出渲染的。
