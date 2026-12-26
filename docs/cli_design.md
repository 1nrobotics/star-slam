# 命令行接口设计：`star` → `star-slam`

2026-12-24。**设计已确认（第 9 节都按建议），还没有实施。**

## 1. 现在的问题

读的是 `star/cli.py`、`star/methods/modes.py` 和 `docker/ros/run_mode.py`。

| 问题 | 具体 |
|---|---|
| 名字太通用 | 主命令叫 `star`，容易和别的程序重名 |
| 同一个词有好几个意思 | `star` 是主命令，也是一种模式（`star live star`）；`star_slam` 是 ROS 包名，也是 `run` 的一个方法，但只能用来重放 |
| 按算法组织，不按目的 | 用户要先知道 `slam` = Voxel-SLAM、`lio` = FAST-LIO2、`star` = FAST-LIO2 + 我们的后端，才知道选哪个 |
| 在线和离线是两个命令 | `run` 和 `live` 选项不同。**`live` 没有 `--map`**：容器里的脚本支持在线定位，宿主机这边没有接上 |
| 地图没有自己的位置 | 「地图」就是某次运行的目录，`--map` 要写运行编号；删掉运行，地图就没了 |
| 重名会混写 | 运行目录用 `mkdir(exist_ok=True)`，两次用同一个 `--name` 会写进同一个目录，不报错。这样坏过一次运行 |
| 看不到运行状态 | 状态只打印在启动它的那个终端里 |

## 2. 命令一览

```
star-slam mapping       建图          [--bag F | --seq S ...] [--name 地图名] [--backend star_slam|voxel_slam]
star-slam localization  在地图里定位  --map 地图名 [--bag F | --seq S ...]
star-slam odometry      纯里程计      [--bag F | --seq S ...]

star-slam map           list | info 名字 | add 运行编号 --name 名字 | rename 旧 新 | remove 名字
star-slam status        现在在跑什么、定位上没有

star-slam build         构建镜像
star-slam eval          评测一次或多次运行
star-slam report        把评测结果汇总成表

star-slam dataset       fetch | convert
star-slam experiment    baseline | replay | refine
```

前三个是给用机器人的人用的，`dataset` 和 `experiment` 是做算法验证用的，两类分开。

## 3. 三种模式

### 默认算法

| 命令 | 默认 `--backend` | 还可以选 | 对应的 launch 参数（不变） |
|---|---|---|---|
| `mapping` | `star_slam`：FAST-LIO2 + 我们的后端 | `voxel_slam` | `mode:=star` / `mode:=slam` |
| `localization` | **由地图决定**：哪个算法建的图就用哪个 | 不用选；写了但和地图不符就报错 | `mode:=star map_dir:=…` / `mode:=slam` + 载入旧会话 |
| `odometry` | `fast_lio`：FAST-LIO2 | 目前只有这一个 | `mode:=lio` |

- 建图默认用 `star_slam` 的理由是**它的地图能用来定位**。轨迹精度互有高低：Voxel-SLAM 在 stadtgarten_seq2 上更准（最终轨迹 0.145 m，对 0.228–0.235 m），在 stadtgarten_seq1 上更差（0.455 m，对 0.193 m），所以保留为选项，`--help` 里写明这个取舍。
- Voxel-SLAM 没有只定位的模式。用它的地图「定位」，实际是多会话建图（[map_reuse.md](map_reuse.md)），只在离线测过。所以 `localization` 遇到 `voxel_slam` 的地图时只接受 `--bag` / `--seq`，在线时报错说明原因。
- Voxel-SLAM 不列为里程计的选项：它的里程计和局部 BA 拆不开。

### 输入：在线还是离线

| 写法 | 含义 |
|---|---|
| 什么都不写 | 在线，从宿主机的 ROS 网络收传感器数据，Ctrl-C 结束 |
| `--bag 文件` | 离线回放一个 bag |
| `--seq 名字 ...` | 离线回放数据集序列（或片段、`all`），带上序列信息，可以评测 |

`--bag` 和 `--seq` 只能写一个。启动时第一行就写明是在线还是离线，免得漏写 `--bag` 却以为在回放。

### 选项

| 选项 | 用在哪 | 说明 |
|---|---|---|
| `--name` | `mapping` | **地图名**（第 4 节） |
| `--map` | `localization`，必填 | 地图名 |
| `--run-id` | 三种模式 | 运行编号。默认 `<模式>_<地图名或输入>_<日期-时间>` |
| `--rate`、`--start` | 只限离线 | 和现在一样 |
| `--record-raw` | 只限在线 | 和现在一样 |
| `--record-cloud`、`--image` | 三种模式 | 和现在一样 |
| `--keep-record` | 只限离线 | 和现在一样（在线一直保留） |
| `--config` | 三种模式 | 上游算法（FAST-LIO2 或 Voxel-SLAM）的配置文件 |
| `--star-config` | `star_slam` | 我们后端的配置文件。现在叫 `--backend-config`，有了 `--backend` 以后会被误读，所以改名 |
| `--map-jud` | `voxel_slam` 的地图 | 和现在一样 |

选项用错了地方（比如在线写 `--rate`）直接报错，不忽略。不接受选项缩写。

## 4. 地图和运行记录

| | 地图 | 运行记录 |
|---|---|---|
| 是什么 | 可以拿来定位的成品 | 某一次运行的全部输入说明、日志、轨迹、评测 |
| 位置 | `$STAR_DATA_ROOT/maps/<地图名>/` | `$STAR_DATA_ROOT/runs/<运行编号>/`（不变） |
| 名字谁起 | 用户，`--name office` | 自动生成，也可以用 `--run-id` 指定 |
| 谁产生 | 只有 `mapping`（和 `map add`） | 每次运行都有 |
| 谁使用 | `localization --map` | `eval`、`report`、`experiment` |
| 生成后会不会变 | 不变，只读 | 评测结果可以追加 |

一次 `mapping --name office` 产生一条运行记录和一张地图。地图里记着来源运行，运行里记着地图名，两边能互相找到。

### 目录

```
maps/office/
  info.json     名字、算法、创建时间、来源运行、输入（在线 / bag / 序列）、上游 commit、镜像编号、关键帧数、范围、大小
  map/          star_slam 的地图目录，内容和格式不变；可以直接给 roslaunch 的 map_dir
```

`voxel_slam` 的地图是 `maps/<名字>/voxel_slam/`，放原来的会话目录。

存地图用**硬链接**：运行目录里那份还在，不多占磁盘，删掉其中一边不影响另一边。地图和运行不在同一个分区时改为复制。实测一张地图 117–297 MB。硬链接两边是同一份数据，所以登记后把文件设为只读；Voxel-SLAM 会改写载入的会话，仍像现在一样先复制再用。

### 不会意外覆盖

- `mapping --name office` **启动前**先查重名，重名就不启动，并提示 `map rename` 或 `map remove`。
- 结束时先写到临时目录，再改名成 `maps/office`。如果这期间有人占了这个名字，地图留在运行目录里，打印补登记的命令。
- `mapping` **没有** `--overwrite`。要换掉旧地图，先明确地改名或删除。
- 运行编号重名同样直接报错，不再混写。
- 名字只能用字母、数字、`.`、`_`、`-`，不能以 `.` 或 `-` 开头：它要当目录名，也要写进 docker 的挂载参数。

### 没写 `--name`

允许。地图留在运行目录里，结束时提示：

```
地图没有登记。要用它定位：star-slam map add mapping_live_20261224-153000 --name <地图名>
```

跑数据集验证时大多不需要登记；现场忘了写名字，也不会白跑。一次跑多条 `--seq` 时不能写 `--name`。

以前的建图运行也用 `map add` 登记，原来的目录不动。

### 什么算有效的地图

`map.json` 存在且关键帧数大于 0 才登记。`map.json` 的 `failure` 不是空的（建图途中里程计失败，[mapping_failure.md](mapping_failure.md)），地图就只到失败之前，登记时和 `map info` 里都给出警告。

### `map list` / `map info`

```
$ star-slam map list
名字     算法        关键帧   大小     创建时间            来源运行
office   star_slam     460   152 MB   2026-12-24 15:30   mapping_office_20261224-152100
```

`map info office` 另外给出路径、范围、输入、上游 commit、重力方向有没有、警告，以及哪些运行用过它。`map remove` 要输入地图名确认；有正在运行的定位在用它时拒绝删除。

## 5. `status`

```
$ star-slam status
localization_office_20261224-160210   在线   地图 office   已运行 12:31
  状态    localized    位置不确定度 0.04 m
  输入    10.0 Hz，最新一帧 0.1 s 前
  匹配    611 / 640，上次 0.8 s 前
```

- 做法：给容器加 docker 标签（运行编号、模式、地图），用来找出正在跑的；容器里的 `run_mode.py` 每秒把最新的 `/star_slam/status` 写进运行目录的 `status.json`（先写临时文件再改名）。宿主机只读文件，仍然不依赖 ROS。
- 没有在跑的：显示最近一次运行的结果。
- `status.json` 超过 3 s 没更新时明说「状态没有更新」，不把旧状态当成现在的。
- `searching` 时说明在等什么：还要走多远（`confirm_left_m`），还是初值附近没找到。
- `--watch` 持续刷新，`--json` 给脚本用。
- 局限：不经过 `star-slam`、自己用 `roslaunch` 启动的看不到。

在线运行同一时间只允许一个：两个会抢同名的节点和话题。离线不限制。

## 6. 新旧命令对照

| 旧 | 新 |
|---|---|
| `star build` | `star-slam build` |
| `star live star --name X` | `star-slam mapping --name X` |
| `star live slam --name X` | `star-slam mapping --backend voxel_slam --name X` |
| `star live lio` | `star-slam odometry` |
| （没有） | `star-slam localization --map X`（在线） |
| `star run star --bag F` / `--seq S` | `star-slam mapping --bag F` / `--seq S` |
| `star run slam --bag F` / `--seq S` | `star-slam mapping --backend voxel_slam --bag F` / `--seq S` |
| `star run lio --bag F` / `--seq S` | `star-slam odometry --bag F` / `--seq S` |
| `star run star --seq S --map 运行` | `star-slam map add 运行 --name M`（一次），然后 `star-slam localization --map M --seq S` |
| `star run slam --seq S --map 运行 [--map-jud X]` | 同上，加 `--map-jud X` |
| `star run fast_lio --seq S` | `star-slam experiment baseline fast_lio --seq S` |
| `star run voxel_slam --seq S` | `star-slam experiment baseline voxel_slam --seq S` |
| `star run star_slam --replay 运行` | `star-slam experiment replay 运行` |
| `star refine hba 运行` | `star-slam experiment refine 运行`（`--name` → `--run-id`，其他选项不变） |
| `star eval 运行 ...` | `star-slam eval 运行 ...`（选项不变） |
| `star report 运行 ...` | `star-slam report 运行 ...`（选项不变） |
| `star faults --map 运行` | `star-slam faults --map 运行`（选项不变）。设计确认以后才加的命令 |
| `star fetch 数据集 ...` | `star-slam dataset fetch 数据集 ...`（选项不变） |
| `star convert 源 目标 ...` | `star-slam dataset convert 源 目标 ...`（选项不变） |
| 选项 `--name`（运行编号） | `--run-id` |
| 选项 `--backend-config` | `--star-config` |
| `python -m star.eval.{ends,ate,sensitivity,init_diag}` | 不变 |

**要留意的一处**：`--name` 的意思变了，以前是运行编号，现在是地图名。只有 `mapping` 还接受 `--name`；其他命令写了会报错，并提示用 `--run-id`。

不变的：ROS 包名、节点名、话题名、launch 参数，Python 包名 `star`，镜像名 `star-slam:dev`，环境变量 `STAR_DATA_ROOT`，`runs/` 的位置和里面的文件。

## 7. 迁移

- **`star` 命令直接去掉**，不留别名：改名就是为了不占这个名字。重新 `pip install -e .` 之后 `star` 消失。
- 用新命令写旧的子命令（`star-slam run …`、`live`、`fetch`、`convert`、`refine`）时不执行，打印换算好的新命令，以非零退出。不自动转发，因为 `--name` 的意思变了。这个提示保留到下一个阶段结束。
- **以前的运行照样能评测**。`meta.json` 新增 `mode`、`backend`、`map` 三个字段，原来的 `method` 继续写同样的值，所以新旧运行能放进同一张 `report` 表。
- 以前的地图不自动登记，需要的用 `map add`。文档里会给出已有几张建图运行的登记命令。

## 8. 实施

四次提交，每次 `pytest` 通过：

1. **地图存放**：`star/maps.py`（登记、查重、改名、删除）和单元测试。不碰 CLI。
2. **新 CLI**：`star/cli.py` 重写解析部分，`modes.live()` 接上地图，运行编号查重，旧命令提示，`pyproject.toml`。
3. **状态**：`run_mode.py` 写 `status.json`，docker 标签，`status` 命令。
4. **文档**：README、AGENTS.md、`docs/`、`datasets/*/README.md`、`manifest.yaml`、Dockerfile 和代码里的说明、`skills/sequence-eval`、测试。现在有约 40 个文件提到旧命令。`docs/progress.md` 和结果文档里「当时执行了什么」是历史记录，**不改**；「怎么重跑」的部分改成新命令。

验证：

| 检查 | 怎么做 |
|---|---|
| 解析 | 单元测试：每个新命令、每个用错的选项、第 6 节每一行旧命令的提示 |
| 地图 | 单元测试：重名、运行中途被占用、名字不合法、跨分区、空地图、删除后另一边还在 |
| 结果没变 | smoke 片段用新命令跑三种模式，与官方脚本的交叉验证 OK；用同一份录制重放后端，输出和改之前逐字节相同 |
| 在线 | 按 [real_robot.md](real_robot.md) 第 5 节的排演：在线建图 → 登记 → **在线定位**（以前没有测过）→ 期间用 `status` 看状态 |
| 没有遗漏 | 搜一遍仓库，除历史记录外没有旧命令 |

## 9. 确认过的决定（2026-12-24，都按建议）

| # | 问题 | 我的建议 |
|---|---|---|
| 1 | 建图默认算法 | `star_slam`。Voxel-SLAM 的精度互有高低（stadtgarten_seq2 上更准，stadtgarten_seq1 和 Corridor01 上更差，多数只跑了一次），而它的地图不能用来在线定位 |
| 2 | 旧命令 `star` | 直接去掉，不留别名 |
| 3 | 重名地图 | 不提供覆盖选项，要先 `map rename` 或 `map remove` |
| 4 | 不写 `--name` 的建图 | 允许，地图留在运行目录里，事后可以登记 |
| 5 | `--backend-config` 改名 | 改成 `--star-config` |
