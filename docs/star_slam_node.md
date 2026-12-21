# 可部署的 star_slam 节点（R2 后端）：核实结果和计划

2026-12-21。状态：**N1、N3、N4、N5 已实现并验证（第 4 节）**；N2 按确认结果不做。分支 `feature/star-slam-node`（从 `feature/tudorun` 的 `cf5030a` 开出）。

目标：把 `ros/star_slam` 里路线 R2 的后端（FAST-LIO2 原样做跟踪 + 我们的关键帧、回环、位姿图，[system.md](system.md) 第 7a 节）做成能在机器人上直接运行的 C++ 节点：和 `slam`、`lio` 两种模式同一个启动入口、同一套输出，离线验证用的就是上机跑的那套（AGENTS.md 优先级 3）。

**不改算法**：后端的估计逻辑、默认参数（局部 BA 仍关闭）和 FAST-LIO2 都不动。所以精度应当和现在完全一样（[results/star_slam.md](results/star_slam.md)：construction_seq2 和 FAST-LIO2 持平，stadtgarten_seq2 略差）。这一步做的是「能部署」，不是「更准」。

## 1. 核实结果（读现有代码）

| 事项 | 现状 | 上机的问题 |
|---|---|---|
| 启动 | `launch/star_slam_backend.launch`，或离线脚本 `docker/ros/run_star_slam.py`；不在 `star_slam.launch` 里 | 两条入口；上机要自己拼 |
| 输入 | `/Odometry` + `/cloud_registered_body`，`TimeSynchronizer` 按时间戳严格配对 | 没问题：FAST-LIO2 这两个话题的时间戳都是 `lidar_end_time`（`laserMapping.cpp:545`、`:593`） |
| 位姿输出 | `/star_slam/odometry`，`frame_id` 写死 `star_slam_world`，`child_frame_id` 照搬 FAST-LIO2 的 `body`；速度为 0；协方差为 0 | 坐标系名和另外两种模式不同（`world → imu`，可配置）；FAST-LIO2 的协方差丢了 |
| 其他输出 | 没有 TF、没有世界系点云、没有 `/star_slam/status` | 规划器（star-nav 的约定，[design.md](design.md) 第 1 节）要里程计 **和** 世界系点云 |
| 回环时位姿跳变 | `/star_slam/odometry` = 修正量 × FAST-LIO2 位姿，回环成立时修正量跳变 | 控制和局部避障需要不跳的位姿。只有一个输出时，使用者没法选 |
| 写文件 | 每帧往 `out_dir/realtime_poses.txt` 写一行，`out_dir` 默认 `/tmp`；`finish` 写位姿、关键帧、回环、耗时 | 长时间运行文件一直变大；默认目录在机器人上不合适 |
| 内存 | 所有关键帧的点云（0.1 m 降采样）一直保留；10–20 分钟的序列峰值约 0.18 GB | 随时长线性增长，没有上限；多长时间会成问题没测过 |
| 地图 | 不保存 | 没有可以给人看或以后复用的地图 |
| 异常输入 | 时间倒退（bag 重放、FAST-LIO2 重启）、输入中断都没有处理 | 状态会错乱或者看不出来 |
| 耗时 | `finish` 时写 `timing.csv` | 运行中看不到后端有没有积压 |

## 2. 计划

每一步一个提交，每步都能单独检查。

| 步 | 内容 | 检查 |
|---|---|---|
| N1 | 节点的输出对齐统一接口（[modes.md](modes.md) 第 3 节）：`/star_slam/odometry`（`world_frame → body_frame`，参数可改；协方差照搬 FAST-LIO2）、TF、`/star_slam/cloud_registered`（当前扫描按发布的位姿变到世界系，有人订阅才发）、`/star_slam/status`（1 Hz JSON，在现有字段外加 `keyframes`、`loops`、`queue`、`backend_ms`、`last_jump_m`）、`/star_slam/finish` | 用同一份 `record.bag` 回放，新旧节点的 `scan_poses.txt`、`realtime_poses.txt` 逐字节相同 |
| ~~N2~~ | ~~不跳的位姿~~：**不做**（2026-12-21 确认只给一个位姿，第 3 节） | — |
| N3 | 入口合并：`star_slam.launch` 加第三种模式 `star`，启动 FAST-LIO2 和本节点；`star run` 和 `star live` 都走这一个 launch；`star_slam_backend.launch` 删掉 | smoke 片段，与官方脚本交叉验证 OK |
| N4 | 上机用的行为：`out_dir` 不设就不写文件（离线脚本照常设）；逐帧的 `realtime_poses.txt` 只在 `record_realtime: true` 时写；`finish` 另外写 `map.pcd`（关键帧点云按最终位姿拼接，体素滤波）；时间倒退时清空后端重新开始并在日志和状态里报告；输入停了 `age_s` 照常增长 | 单元自检（合成数据）加时间倒退的情况；`star live` 用 smoke 片段跑一次 1 倍速 |
| N5 | 文档：`modes.md`、`system.md`、`real_robot.md`（上机步骤）、`configs/` 的参数来源标签 | `pytest`；文档里的命令都实际跑过一次 |

每步改完都重新 `star build`（镜像构建时跑自检）并跑 smoke（[skills/sequence-eval](../skills/sequence-eval/SKILL.md)）。因为不改估计逻辑，两条验收序列只用已有的 `record.bag` 回放核对结果逐字节不变，不重跑完整运行；如果不一致，先查原因，不往下做。

不做的：改局部 BA 或回环的算法、调参、路线 R3（改 FAST-LIO2）、地图复用和重定位（R2 的 S5）、内存上限（先在 N4 的状态里报出关键帧数和内存，等有长时间数据再定）、真机（没有传感器）。

## 3. 确认结果（2026-12-21）

1. 模式名：`mode:=star`。
2. 坐标系：**只给一个位姿**，和另外两种模式一样：`/star_slam/odometry` 和 TF `world → imu`，回环成立时会跳。所以 N2 不做；需要不跳的位姿时，现在只能直接订阅 FAST-LIO2 的 `/Odometry`。
3. 按 R2 精度的现状做部署（精度不超过 FAST-LIO2，这次也不会变）。

## 4. 实现和验证（2026-12-21）

实现：`ros/star_slam/src/star_slam_node.cpp`（节点重写，估计逻辑不动）、`backend.cpp/.h`（加了 `stats()`、`write_map()`，`finish("")` 不写文件；`processed_` 改成在锁里写）、`launch/star_slam.launch`（`mode:=star`）、`docker/ros/run_mode.py`、`star/methods/modes.py`（`star` 模式）、`star/cli.py`（`star run star`、`star live star`、`--backend-config`）。删掉了 `launch/star_slam_backend.launch` 和 `docker/ros/run_star_slam.py` 的 `--bag`；`star run star_slam` 只剩 `--replay`。`ros/star_slam/LICENSE` 放了 GPL-2.0 全文。

镜像 `c4f3a6f46f29`（自检全部通过，新加的一项：关键帧地图写出 59090 点、读回相同）。每项跑 1 次：

| 检查 | 运行 | 结果 |
|---|---|---|
| 结果不变：同一份 `record.bag` 回放（3 倍速），旧镜像 `4299f0b9e511` 对新节点 | `ab_old_*` / `ab_new_*`，源是 `star_slam_smoke_20261214a`、`star_slam_construction_seq2_20261214a`、`star_slam_stadtgarten_seq2_20261214a` | 三条上 `scan_poses.txt`、`scan_poses_local.txt`、`keyframes.txt` **逐字节相同**；`loops.txt` 除了耗时一列相同。smoke 上 `realtime_poses.txt` 也相同 |
| 实时位姿的差别是不是改动造成的 | 旧镜像在 construction_seq2 上再回放一次（`ab_old2_*`） | 新对旧：5870 帧里 10–11 帧不同，最大 1.1–1.2 cm（stadtgarten 4 / 8631 帧，0.5 cm）；**旧对旧也是 11 帧、1.2 cm**。原因是回环的修正量在哪一帧开始生效取决于后端线程什么时候算完，和改动无关 |
| 完整运行 + 评测 | `star_smoke_20261221`（`star run star --seq smoke`，1 倍速） | 1424 / 1428 帧；四条轨迹对齐 B 都是 0.051 m（和 2026-12-14 的 star_slam smoke 相同）；与官方脚本交叉验证 4 条都 OK（差 0.15 mm）。`launch_exit` 0，`status.queue` 0 |
| 实时输入 | `star_live_rehearsal_20261221`（`star live star --record-raw`，另一个容器播放 `smoke_driver2.bag`，和 [real_robot.md](real_robot.md) 第 5 节的排演一样） | 1424 帧，状态每 5 秒一行，`rate_hz` 9.5–10、`queue` 0；退出时写出全部文件和 `map.pcd`。事后在 `meta.json` 填了序列名才评测：四条轨迹对齐 B 都是 0.049 m，交叉验证 OK |
| 输入时间倒退 | `star_live_reset_test_20261221`（同上，bag 的前 20 s 播两遍） | 第二遍开头日志里有一条警告，`resets` 变成 1；最终轨迹只有第二遍的 197 帧。FAST-LIO2 自己只清了缓冲（`lidar loop back, clear buffer`），它的地图和状态没有重置，所以第二遍的位姿接在第一遍的地图上 |

没有做的：两条验收序列的 1 倍速完整运行（估计逻辑没变，回放已经逐字节对过）；长时间运行的内存（状态里能看到关键帧数，没有上限）；真机。

没解决的：

- `realtime_poses.txt` 和 `traj_imu.tum` 在时间倒退之后两遍都有，时间戳不单调。只在 `record_realtime` 时写，上机默认不写。
- FAST-LIO2 在时间倒退后不重置（上游行为）。真机上 FAST-LIO2 重启时它自己从头开始，后端也会跟着重来；bag 重放时两者不一致。
