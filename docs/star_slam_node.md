# 可部署的 star_slam 节点（R2 后端）：核实结果和计划

2026-12-21。状态：**计划，等确认后再写代码**。分支 `feature/star-slam-node`（从 `feature/tudorun` 的 `cf5030a` 开出）。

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
| N2 | 不跳的位姿（第 3 节问题 2）：另发 `/star_slam/odometry_smooth`（FAST-LIO2 的位姿，`odom_frame → body_frame`），TF 按 REP-105 发 `world → odom`（修正量）和 `odom → imu` | 回放时检查 `world→odom × odom→imu` 等于 `/star_slam/odometry` |
| N3 | 入口合并：`star_slam.launch` 加第三种模式（第 3 节问题 1），启动 FAST-LIO2 和本节点；`star run` 和 `star live` 都走这一个 launch；`star_slam_backend.launch` 删掉 | smoke 片段，与官方脚本交叉验证 OK |
| N4 | 上机用的行为：`out_dir` 不设就不写文件（离线脚本照常设）；逐帧的 `realtime_poses.txt` 只在 `record_realtime: true` 时写；`finish` 另外写 `map.pcd`（关键帧点云按最终位姿拼接，体素滤波）；时间倒退时清空后端重新开始并在日志和状态里报告；输入停了 `age_s` 照常增长 | 单元自检（合成数据）加时间倒退的情况；`star live` 用 smoke 片段跑一次 1 倍速 |
| N5 | 文档：`modes.md`、`system.md`、`real_robot.md`（上机步骤）、`configs/` 的参数来源标签 | `pytest`；文档里的命令都实际跑过一次 |

每步改完都重新 `star build`（镜像构建时跑自检）并跑 smoke（[skills/sequence-eval](../skills/sequence-eval/SKILL.md)）。因为不改估计逻辑，两条验收序列只用已有的 `record.bag` 回放核对结果逐字节不变，不重跑完整运行；如果不一致，先查原因，不往下做。

不做的：改局部 BA 或回环的算法、调参、路线 R3（改 FAST-LIO2）、地图复用和重定位（R2 的 S5）、内存上限（先在 N4 的状态里报出关键帧数和内存，等有长时间数据再定）、真机（没有传感器）。

## 3. 需要你确认

1. **模式名**：建议 `mode:=star`（`roslaunch star_slam star_slam.launch mode:=star config:=… fast_lio_config:=…`）。另外两种叫 `slam`、`lio`，这个是「FAST-LIO2 + 我们的后端」。
2. **坐标系约定**：建议按 REP-105 同时给两个位姿：`/star_slam/odometry`（世界系，回环时会跳，和另外两种模式同名同义）和 `/star_slam/odometry_smooth`（FAST-LIO2 的里程计系，不跳但会漂）；TF 是 `world → odom → imu`。另外两种模式的 TF 是 `world → imu`，不改。
3. **R2 的精度没有超过 FAST-LIO2**，这次也不会变。作为可部署的节点，它比 `lio` 模式多的是回环、全局位姿和地图；在 stadtgarten_seq2 上比 FAST-LIO2 差 1.0–1.6 cm。按这个现状做部署，可以吗？
