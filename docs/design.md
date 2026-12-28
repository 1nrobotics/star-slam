# 整体设计（与 star-nav 的衔接）

> 2026-12-14：仓库的定位改为「定位系统 + 验证工具」，系统本身的设计见 [system.md](system.md)。本文关于 star-nav 衔接的部分已推迟；第 4 节的仓库结构以 system.md 第 6 节为准。

> 2026-12-28：重新开始接 star-nav，先只用建图模式的里程计。接口和开环验证已经做了，结果和后面的方案见 [star_nav_integration.md](star_nav_integration.md)，和本文第 3 节不同的地方以那份为准。

> 2026-12-19：lightning-lm 不集成进系统，仍然作为对标方法用于对比评估。做了探查运行（[lightning_lm_notes.md](lightning_lm_notes.md)）；下文里的 `star run lightning_lm` 和单独的 ROS2 镜像是否还照这样做没有定，见那份文档第 7 节。

写于 2026-12-13。状态：范围已确认（见下），细节仍是提案。除了「已完成」标出的部分，这里描述的都还没实现。

**2026-12-13 确认的范围**：

- 本仓库的目标是一套完整的定位系统，目前只用公开数据集验证。
- 顺序：先 FAST-LIO2（已完成），再 BALM，再 lightning-lm。
- **暂时不接 star-nav。** 第 3 节、4.2 节和步骤 4–6 保留作为以后的方向，现在不做。以后要接时采用 3.3 的方案 A。
- 保持 ROS1；lightning-lm 单独用 ROS2 镜像。

当前要做的是第 6 节的步骤 1–3。BALM 的核实结果见 [balm_notes.md](balm_notes.md)。

本文回答三个问题：

1. star-slam 以后作为 star-nav 的一部分和规划一起用，两个仓库怎么衔接。
2. 仓库结构怎么调整，才能同时支持离线验证和在线定位。
3. agent 和规则怎么组织（参照 star-nav）。

## 1. 现状

**star-slam**（本仓库）：离线验证。`star fetch → run → eval → report`，ROS1 Noetic 只在 Docker 里，目前只有 FAST-LIO2 × RTK-SLAM 数据集。

**star-nav**（核实于 `main` 的 `bfac01d`，2026-12-03）：

- ROS1 Noetic 的 catkin 工作空间，仓库本身就是 `src` 目录。根许可证 GPLv3，各包保留自己的许可证。
- 规划器藏在一个接口后面（`star_nav_bringup/launch/planner.xml`）：机器人声明 `robot_type`，类型决定规划器（`aerial` → EGO，`legged` → CMU）。
- 规划器的输入是两个话题：**里程计**（`odom_topic`）和**世界系下的点云**（`cloud_topic`）。CMU 规划器内部叫 `/state_estimation` 和 `/registered_scan`。
- 仿真里这两样都是真值：MuJoCo 直接给出机体位姿和世界系点云。`docs/SENSORS.md` 写明，真机上世界系点云应该来自激光惯性里程计的配准点云（举的例子就是 FAST-LIO）。
- 两种腿式机器人目前只有仿真；`docs/HARDWARE.md` 列出的真机缺口第一项就是「用里程计替换仿真真值」。
- `main` 不含硬件相关代码，传感器相关的放 `hardware/*` 分支。
- 测试在本地跑（`scripts/run_local_tests.sh`），不在 GitHub 上跑。
- 仿真器目前**不输出 IMU**，激光是整圈同一时刻投射、没有逐点时间戳。

所以 star-nav 缺的正是 star-slam 能提供的东西：一个经过验证的里程计和配准点云来源。

## 2. star-slam 的两个角色

| | 离线验证（现在） | 在线定位（以后，给 star-nav） |
|---|---|---|
| 输入 | 数据集 bag | 实时传感器，或仿真器 |
| 输出 | 运行目录里的文件 | 里程计话题、世界系点云话题、TF |
| 关心什么 | 精度（检查点误差）、可复现 | 延迟、频率、不发散、坐标系符合规划器的约定 |
| 在哪跑 | Docker，宿主机 CLI 调度 | 机器人的 catkin 工作空间 |

设计的核心是**两个角色共用同一套启动文件和配置**。这样离线验证过的那套东西，就是机器人上跑的那套东西。现在做不到这一点：`docker/ros/run_fast_lio.py` 用 `rosparam load` 加 `rosrun` 启动 FAST_LIO，这条路径只存在于容器里。

## 3. 两个仓库的衔接

### 3.1 定位接口（放在 star-nav 里，仿照 `planner.xml`）

在 star-nav 里加 `star_nav_bringup/launch/localization.xml`，规则和规划器一样：**参数描述机器人和传感器，不描述算法；由一个参数选后端。**

| `localization` | 来源 | 用在哪 |
|---|---|---|
| `truth`（默认） | 仿真器的真值，即现在的行为 | 仿真，规划器的测试 |
| `fast_lio` | star-slam 的 FAST-LIO2 后端 | 真机；带 IMU 的仿真 |
| 以后：`lightning_lm` 等 | | |

不管哪个后端，对规划器的输出都一样：

| 输出 | 类型 | 约定 |
|---|---|---|
| 里程计 | `nav_msgs/Odometry` | 世界系 → **机体系**（不是 IMU 系）；世界系 z 轴向上、与重力对齐；频率不低于激光帧率 |
| 配准点云 | `sensor_msgs/PointCloud2` | 世界系，已去畸变，与里程计时间戳对应 |
| TF | | `world → body` |

规划器一侧不需要改：它已经只认 `odom_topic` 和 `cloud_topic`。

### 3.2 适配节点（放在 star-slam 里）

FAST_LIO 的原生输出不满足上面的约定，有两处差别，都是第一阶段核实过的：

- `/Odometry` 是 **IMU** 的位姿，不是机体的。
- 世界系是**初始 IMU 系**，没有对齐重力。IMU 斜装或启动时机体不平，地图就是歪的。地面规划器把 z 当高度用，这会直接出错。

所以 star-slam 提供一个小的适配节点 `nav_adapter`：订阅后端的原生输出，用初始静止段的加速度估计重力方向，把世界系调平；再用 IMU → 机体的外参换算位姿；按接口约定重新发布。它不改上游代码，也不参与估计。

离线评测已经在宿主机上做了同样的换算（杆臂、对齐）。适配节点上线后，要用同一批数据验证两条路径给出的机体轨迹一致。

### 3.3 star-nav 怎么拿到 star-slam

star-slam 新增一个 catkin 包 `ros/star_slam_bringup`（启动文件、后端配置、适配节点）。star-nav 的工作空间里需要它和 FAST_LIO、Livox 消息包。三种放法：

| 方案 | 做法 | 问题 |
|---|---|---|
| A（推荐） | star-nav 文档里写一步：把 star-slam 克隆到工作空间旁边并 `--recursive`，`localization:=fast_lio` 时才需要。star-nav 的 `main` 不含任何 SLAM 代码，`localization.xml` 在找不到包时给出明确报错 | 多一步安装 |
| B | star-nav 把 star-slam 作为 submodule | star-nav 每次克隆都带上 SLAM；许可证问题见下 |
| C | 把代码拷进 star-nav | 两份代码要同步；许可证问题最重 |

**许可证需要先确认**：FAST_LIO 和 BALM 的 LICENSE 是 GPL-2.0，star-nav 整体按 GPLv3 发布。我没有在 FAST_LIO 的源码里找到 "or any later version" 的字样；如果它是仅 GPLv2，就不能和 GPLv3 代码合并成一个作品分发。方案 A 下它们是通过话题通信的独立程序、分开分发，问题最小。这不是法律意见，合并分发前应当确认。

### 3.4 仿真里闭环（规划 + SLAM 一起测）

要让 `localization:=fast_lio` 在 star-nav 的仿真里跑，仿真器需要补两样东西（改动在 star-nav）：

- 输出 IMU（角速度、比力，带噪声和零偏选项）。
- 激光输出传感器系的点和逐点时间，最好按真实扫描方式在一帧内分时投射；否则 FAST-LIO 的去畸变没有东西可做，测不出运动畸变的影响。

之后可以加一类测试：同一个任务分别用 `truth` 和 `fast_lio` 跑，比较任务是否完成，以及里程计相对真值的误差。star-nav 的 `planner-lab` 已经有「每次运行都量一个余量」的做法，定位误差可以作为它的一个新量。

这一步工作量不小，排在真机之前还是之后，需要你定（见第 7 节）。

## 4. star-slam 的仓库结构

```
AGENTS.md                 规则（已完成）
skills/                   任务指南；.claude/skills 链接到这里（已完成第一个）
star/                     宿主机 CLI，不依赖 ROS
  methods/                每个方法一个模块，实现同一个接口（见 4.1）
  datasets/               每个数据集一个模块
  eval/ export.py report.py convert/ data/
ros/                      新增：catkin 包，离线和在线共用
  star_slam_bringup/
    launch/localization.xml        入口：按参数选后端
    launch/backends/fast_lio.xml   一个后端需要的全部东西
    config/<sensor>.yaml           按传感器的配置（现在的 configs/ 移到这里）
    scripts/nav_adapter.py         适配节点
docker/                   镜像；容器里用 roslaunch 启动 ros/ 下的同一套文件
datasets/ third_party/ patches/ tests/ docs/
```

### 4.1 方法接口

现在 `star run` 里写死了 `fast_lio`。加 BALM 和 lightning-lm 之前先提炼接口，分两类：

| 类别 | 例子 | 输入 | 输出（都写进运行目录） |
|---|---|---|---|
| 里程计 / SLAM | `fast_lio`、`lightning_lm` | bag + 配置 | `traj_imu.tum`、`frames/`、`map.pcd`、耗时和资源日志、`meta.json` |
| 精修 | `balm` | 另一次运行的目录 | 新的运行目录，同样的文件，`meta.json` 里记录来源运行 |

**运行目录的文件格式就是接口。** 评测和报告只读运行目录，所以对任何方法、任何组合（FAST-LIO2、FAST-LIO2 + BALM、lightning-lm）都不用改。

每个方法可以有自己的镜像：FAST-LIO2 和 BALM 用现在的 ROS1 镜像；lightning-lm 是 ROS2 原生的，单独一个 Humble 镜像，输入用 `star convert` 转成 db3。本仓库自己的代码保持 ROS1。

### 4.2 评测要补的内容

现在的评测只回答「轨迹准不准」。给规划用还要回答下面几个问题，这些量大多能从已有的运行目录算出来：

| 量 | 为什么规划关心 |
|---|---|
| 输出延迟（扫描结束到位姿发布） | 延迟大，机器人按过时的位置避障 |
| 输出频率和最长间隔 | 位姿断流时路径跟踪会失控 |
| 重力对齐误差（调平后世界系 z 轴与真实竖直方向的夹角） | 地面规划器按高度区分地面和障碍 |
| 局部一致性（短时间窗内的相对误差） | 局部避障只看最近几秒的地图，全局漂移影响小 |
| 配准点云的厚度（平面上点的离散程度） | 墙和地面变厚会缩小可通行空间 |

延迟目前没有记录，需要在容器里的运行脚本加时间戳。

### 4.3 媒体（已完成）

视频不进 git，放在 GitHub release `media` 的附件里，文档用链接；`.gitignore` 排除 `*.mp4`、`*.mov`、`*.gif`。做法与 star-nav 的 `site-assets` release 相同。

## 5. agent 和规则

照 star-nav 的三层做法：

| 层 | star-nav | star-slam |
|---|---|---|
| 规则 | `AGENTS.md`：优先级、仓库规则、工作流程、验证要求 | `AGENTS.md`（已完成）。内容是这个项目一开始就定下的规矩：上游只读、补丁写原因、数据和视频不进仓库、先计划后写代码、不确定就问、不为结果好看而调参 |
| 任务指南 | `skills/<名字>/SKILL.md` + 脚本，脚本输出一行 JSON；`.claude/skills` 链接过去 | `skills/`（已完成第一个 `sequence-eval`） |
| 本地测试 | `scripts/run_local_tests.sh` 分组运行，推送前全过 | 建议照做，见下 |

计划中的 skill：

| Skill | 任务 | 何时写 |
|---|---|---|
| `sequence-eval` | 跑一条序列并评测，判断结果是否可信 | 已完成 |
| `add-method` | 接入一个新方法：submodule、镜像、配置的来源标注、输出转成运行目录格式、许可证 | 接 BALM 时一起写，用 BALM 当第一个例子 |
| `add-dataset` | 接入一个新数据集：核实清单、manifest、真值和标定的读取 | 接第二个数据集时 |
| `slam-lab` | 仿照 `planner-lab`：先定问题和判断规则，再在同一批数据上比较两个方法或两组参数，每轮记日志 | 做三方对比时 |

**本地测试**：建议加 `scripts/run_local_tests.sh`，分三组：`unit`（pytest，几秒）、`build`（构建镜像）、`smoke`（跑 smoke 片段并检查交叉验证）。这和 star-nav 的做法一致，也绕开了目前 CI 推不上去的问题。GitHub 上的 CI 可以以后再加，内容就是调这个脚本。

## 6. 步骤

每一步一个分支和 PR，做完在 `docs/progress.md` 记录。

| 步 | 内容 | 完成标志 |
|---|---|---|
| 0 | 视频移出仓库；`AGENTS.md`、第一个 skill、本文 | 本 PR |
| 1 | 提炼方法接口；新增 `ros/star_slam_bringup`，容器改用 roslaunch 启动；本地测试脚本 | 两条验收序列的结果与现在的基线一致 |
| 2 | BALM：先写 `docs/balm_notes.md` 等确认，再集成 `star refine balm` | 精修前后的检查点误差对比表 |
| 3 | lightning-lm 对比评估（不集成进系统）：单独的 ROS2 镜像，`star run lightning_lm`（做法未定，见本文开头 2026-12-19 的说明） | 三方对比报告 |
| 4 | 适配节点 `nav_adapter` 和面向规划的评测量 | 适配节点输出的机体轨迹与离线换算一致；新指标进报告 |
| 5 | star-nav 一侧：`localization.xml`，默认 `truth` | star-nav 现有测试全过，行为不变 |
| 6 | 闭环：仿真器加 IMU 和逐点时间，或直接上真机 | 同一任务用 `truth` 和 `fast_lio` 都能完成 |

第 1–4 步只动 star-slam，第 5–6 步动 star-nav。

## 7. 需要确认的问题

第 2–4、6 项与接 star-nav 有关，已推迟。

1. ~~衔接方式~~：**已定，方案 A**。
2. **许可证**：FAST_LIO / BALM 是 GPL-2.0，star-nav 是 GPLv3。按方案 A 分开分发可以接受吗？还是需要先向上游确认是否「GPL-2.0 或更高版本」？
3. **先仿真闭环还是先真机**：第 6 步要给 star-nav 的仿真器加 IMU 和逐点时间。先做这个，还是先在真机（哪种机器人、什么激光）上接？
4. **规划需要的是里程计还是带地图的定位**：FAST-LIO2 只给里程计，长时间会漂，也不能在已有地图里重定位。star-nav 现在的任务（航点、自主探索）用里程计就够。如果以后要「在建好的地图里导航」，就需要定位功能，这正是 lightning-lm 有而 FAST-LIO2 没有的，会影响第 3 步对比时看重什么。
5. **本地测试代替 CI**：同意第 5 节的做法吗？
6. **步骤顺序**：BALM（第 2 步）和 lightning-lm 对比（第 3 步）是离线验证的事，适配节点（第 4 步）是为导航准备的。按上面的顺序，还是把第 4 步提前？
