---
name: sequence-eval
description: 在 RTK-SLAM 数据集的一条序列（或 smoke 片段）上跑一个 SLAM 方法并评测检查点误差，判断这次结果是否可信。改了 docker/、configs/、patches/、submodule 或评测代码之后用它；要给出某条序列的精度和性能数字时也用它。
---

# 跑一条序列并评测

所有命令在仓库根目录、已激活 `.venv` 的环境下运行。数据和结果在 `$STAR_DATA_ROOT`（默认 `~/star_data`）。

序列名：`construction_seq2`、`stadtgarten_seq2`（两条验收序列），`smoke`（145 s 片段，561 MB，日常检查用）。另外两条 `construction_seq1`、`stadtgarten_seq1` 只在全面对比和地图复用实验里用（[docs/results/comparison.md](../../docs/results/comparison.md)）。

TudoRun（机器人上的 Mid-360，动捕真值）不走这个流程：它没有检查点，也没有官方脚本，`star eval` 用不了。取数据用 `star fetch tudorun --seq <序列>`，运行用 `star run slam|lio --bag`，误差用 `python -m star.eval.ate`（只打印）。口径和已有的数字见 [datasets/tudorun/README.md](../../datasets/tudorun/README.md) 第 6 节和 [docs/results/tudorun.md](../../docs/results/tudorun.md)。这份指南里的两条规则（有差别时至少再跑一次、单帧最大耗时超过 100 ms 的运行不能用）照样适用。

M3DGR 的 Corridor01、Corridor02（真实长走廊，退化场景）也不走这个流程：真值只有首尾两个时刻的相对位姿。取数据用 `star fetch m3dgr --seq Corridor01 Corridor02`，运行用 `star run <模式> --bag $STAR_DATA_ROOT/m3dgr/bags/<序列>.bag --name <名字>`（每次运行用不同的名字，同名会写进同一个目录），误差用 `python -m star.eval.ends <run_id> --seq <序列>`（只打印；加 `--official-python` 和官方脚本对数）。改了里程计、退化判断、回环或定位状态的逻辑时要跑这两条，Corridor02 建图目前是失败的，至少跑 2 次。改了定位还要在 Corridor01 的地图里定位 Corridor02（`star run star --bag … --map <Corridor01 的 star 运行>`，2 次），看 `star_slam/states.txt`：两条长走廊都该报 `lost`，而且**每一次找回的位置都要核对**（走廊互相很像，认错时内点率也有 0.9）。口径见 [datasets/m3dgr/README.md](../../datasets/m3dgr/README.md) 第 6 节，已有的数字见 [docs/results/m3dgr.md](../../docs/results/m3dgr.md)。

## 1. 构建镜像

```bash
star build
```

改了 `docker/`、`patches/` 或 submodule 之后必须重做。完成标志：命令返回 0。

构建时会跑 `star_slam_selftest`。改了 `localizer.cpp` 或它的参数以后，再手动跑一次扩展测试（约 10 分钟，机器忙时更久，结束前可能没有输出）：

```bash
docker run --rm star-slam:dev rosrun star_slam star_slam_selftest extended
```

它在 20 个随机种子的「别处的地图」里搜索，都不该接受；另有一条 `known issue`（人给的初值错 9 m 会定在错的地方），是已知的失败，不算不通过。打印 `GONE` 表示它不再出现，去改 [docs/false_localization_plan.md](../../docs/false_localization_plan.md) 第 8.3 节。

改了定位的状态逻辑（`localizer.cpp`、`input_watch.h`、`star_slam_node.cpp`）或 FAST-LIO2 的版本和配置以后，跑故障试验（44 个场景：33 个定位、11 个建图，每个约 2.7 分钟，全部约 2 小时，期间机器不要有别的重负载）：

```bash
star faults --map <smoke 上的 star 运行>            # 全部；--list 列出场景，--only <名字>... 只跑几个
```

每个场景打印 `ok` 或 `FAIL` 和原因，有一个不过就以非零退出。已知不过的是 `lidar_10s_at_64` 和 `lidar_10s_at_117`（恢复慢，不是误报），见 [localization_lifecycle_plan.md](../../docs/localization_lifecycle_plan.md) 第 6 节。通过条件在 `star/methods/faults.py` 开头。参考轨迹是建图那次运行自己的 `traj_final.tum`，不是真值。每个场景的 `fault.json` 里 `states` 是状态变化的时刻和原因。

## 2. 取数据

```bash
star fetch rtk_slam --clip smoke                 # smoke 片段
star fetch rtk_slam --seq construction_seq2      # 完整序列（精简下载）
```

已下载过会校验后跳过。完成标志：返回 0，sha256 校验通过。完整序列是 10–30 GB 原始数据的精简版，下载前确认磁盘空间。

## 3. 运行

```bash
star run slam --seq smoke           # slam 模式（Voxel-SLAM），经 star_slam.launch 和统一接口
star run lio --seq smoke            # lio 模式（FAST-LIO2），同上
star run voxel_slam --seq smoke     # 基线：直接读 Voxel-SLAM 的原生输出
star run fast_lio --seq smoke       # 基线：直接读 FAST-LIO2 的原生输出
star run star --seq smoke           # star 模式：FAST-LIO2 + 自己的后端，同一个 launch 和统一接口
```

`slam` / `lio` 是系统对外的两种模式（[docs/modes.md](../../docs/modes.md)），改了 `ros/star_slam` 的 launch 或接口节点、`docker/ros/run_mode.py`、`star/methods/modes.py` 之后跑这两个。`voxel_slam` / `fast_lio` 不经过接口，是以前所有结果的来源，用来对数：同一条序列上两条路径的结果应该在重复运行的波动之内。

按 1 倍速回放，耗时等于数据时长（smoke 约 2.5 分钟，验收序列 10–15 分钟）。命令最后打印 `run directory: .../<run_id>`。

`fast_lio` 的完成标志：运行目录里有 `traj_imu.tum`、`frames/alidarPose.csv` 和 `meta.json`。位姿帧数应接近 LiDAR 帧数（smoke：1423 / 1428）。帧数明显偏少时先看 `fast_lio.log`，不要直接重跑。

Voxel-SLAM 的完成标志：`traj_imu.tum`（实时）、`traj_final.tum`（最终）和 `meta.json`；`run_info.json` 里 `state_file_written` 为 true。初始化失败会重置重来，这段时间没有位姿（smoke：重置 17 次，最终 1246 / 1428 帧，实时 1255 帧；stadtgarten_seq2：重置 17 次，最终 8454 / 9216 帧；construction_seq2 不重置），日志在 `voxel_slam.log`（`slam` 模式是 `star_slam.log`）。重置次数用 `grep -c Reset` 数。这几个数在不丢消息时每次都一样。stadtgarten_seq2 如果是重置 4 次、最终 8583 帧，说明回放开头丢了消息：看日志里的 `Time0:`，应该是 bag 里第一条 IMU 的时间戳（`1762269335.632626`；construction_seq2 是 `1764590367.959958`）。原因和处理见 [docs/results/modes.md](../../docs/results/modes.md) 第 1 节。

`slam` / `lio` 的完成标志：`traj_imu.tum`（`slam` 还有 `traj_final.tum`）和 `meta.json`；`run_info.json` 里 `launch_exit` 为 0，`slam` 的 `state_file_written` 为 true。帧数和上面两个基线相同（`lio` smoke：1424 / 1428），日志在 `star_slam.log`。命令结束时会打印每条轨迹的位姿数、路径长度、首尾距离和最大单步位移。

`slam` / `lio` 的其它选项：

- `--start <秒>`：从 bag 的第几秒开始播。用来查初始化的问题（[docs/voxel_slam_issues.md](../../docs/voxel_slam_issues.md)）；验收结果一律从头播。
- `--map <以前的 slam 运行>`（只有 `slam`）：读入那次运行保存的地图，在里面找回环（[docs/map_reuse.md](../../docs/map_reuse.md)）。结束时打印 `prior map: …`；写着 `NOT relocalised` 时这次运行和地图没有接上，轨迹在自己的坐标系里。内存要够：实测 construction 的两条序列一起 4.5 GB，stadtgarten 的两条一起 10–11 GB。实时轨迹可能在序列中途才进入地图坐标系，这时 `eval/` 里整条实时轨迹的对齐 B 没有意义、和官方脚本的交叉验证会不一致，看 `eval_map/`。
- `slam` 结束时如果打印 `WARNING: Voxel-SLAM reset after initialising; sessions [...]`：初始化成功以后又重置过，轨迹只有最后一个会话的，前面一段没有位姿。评测时看「检查点 n/总数」有没有少。
- 想知道初始化为什么反复失败：`python -m star.eval.init_diag log <run_id>` 把每次尝试分成「成功 / 收敛但平面不够（退化）/ 没收敛」；`python -m star.eval.init_diag scene --seq <序列> --at <秒>` 数设备静止处原始点云里的平面（我们自己的近似实现，只用来比较位置，见 `docs/voxel_slam_issues.md` 第 8 节）。两个都只打印，不写文件。

自己录的 bag 用 `star run slam|lio --bag <文件>`：没有检查点，不能做第 4 步，只能看上面打印的统计。接实时传感器用 `star live slam|lio`，步骤和排演方法见 [docs/real_robot.md](../../docs/real_robot.md)。

有节点自己退出时，`run_info.json` 里有 `node_ended`，命令以非零退出，这次运行不能用来评测。

`star` 建图时里程计失败的，`run_info.json` 里有 `mapping_failed`（原因），运行提前结束，命令以非零退出，轨迹和地图只到失败之前（[docs/mapping_failure.md](../../docs/mapping_failure.md)）。这样的运行如实记成失败，不要拿剩下的一段当整条序列的结果：`star eval` 打印的检查点数（例如 26/26）只算轨迹覆盖到的那一段。改了这部分的代码或门槛后跑 `star faults` 里 `map_` 开头的场景。

`star` 的完成标志：`traj_imu.tum`、`traj_fast_lio.tum`、`traj_final.tum`、`star_slam/keyframes.txt` 和 `star_slam/map.pcd`；`run_info.json` 里 `launch_exit` 为 0，`status.queue` 为 0。改了 `ros/star_slam` 的后端节点、`launch/star_slam.launch` 的 `star` 部分之后跑它。比较后端有没有用时，拿同一次运行的 `eval_fast_lio` 和 `eval_final` 比，不要和另一次 FAST-LIO2 运行比。只想重跑后端时用 `star run star_slam --replay <带 record.bag 的 run>`（原运行要加 `--keep-record`）。回放的输入相同，结果就完全相同；比较两次回放前先确认两边的 `star_slam_odometry_received` 相等（少收一条，关键帧就整体错开一帧，局部 BA 的结果会差约 0.005 m）。

1 倍速运行时机器上不要有别的重负载（构建、HBA、另一个运行）：FAST-LIO2 来不及处理就会丢精度（construction_seq2 上出现过 0.046 → 0.119 m）。`eval/summary.json` 的 `performance.frame_ms.max` 超过 100 ms 时这次运行不能用。

已知的例外：`stadtgarten_seq2` 原始数据的 IMU 比 LiDAR 早结束 58 s，所以只有 8631 / 9216 帧位姿，这不是故障。

## 4. 评测

```bash
star eval <run_id>
```

结果在 `<run_id>/eval/summary.json`（实时轨迹）；有 `traj_final.tum` 时还有 `<run_id>/eval_final/summary.json`（最终轨迹），star_slam 还有 `eval_local/` 和 `eval_fast_lio/`，每份都要检查。这次结果可信，需要同时满足：

```bash
python3 - <<'PY' ~/star_data/runs/<run_id>/eval/summary.json
import json, sys
s = json.load(open(sys.argv[1])); m, c = s["main"], s["cross_check"]
print(json.dumps({
    "matched": m["checkpoints_matched"], "in_span": m["checkpoints_in_span"],
    "se3_agrees": c["se3_agrees"], "n_match": c["n_match"],
    "diff_se3_mm": None if c["diff_se3"] is None else round(c["diff_se3"] * 1e3, 3)}))
PY
```

- `matched == in_span`：每个检查点都找到了静止段。
- `se3_agrees` 和 `n_match` 都是 `true`：与官方脚本在相同取点方式下的 SE3 结果相差不超过 1 mm，点数一致。

任何一项不满足都要停下来查原因并报告，不要改阈值。

带 `--map` 的运行，`star eval` 还会写 `eval_map_final/`（最终轨迹）和 `eval_map/`（实时轨迹）：**对齐 M**，用地图那次运行的检查点定「地图坐标系 → ENU」，不对这次运行做拟合。这个数没有官方脚本可以交叉验证。实时轨迹只算位姿进入地图坐标系之后的检查点，输出里的 `skipped` 列出被跳过的。没接上时不写这两个目录。

construction_seq1 的检查点 MS0004 真值时间戳比设备停稳早 2.7 s，按规程算它一个点就有 0.7 m 的误差。`star eval` 不做特殊处理；要看它的影响用 `python -m star.eval.sensitivity <run_id>`（只打印，不写文件），地图是 construction_seq1 时再加 `star eval <run_id> --map-exclude MS0004`。报告这条序列时两种数都写。

## 5. 与基线比较

基线数字在 [docs/results/phase1.md](../../docs/results/phase1.md)、[voxel_slam.md](../../docs/results/voxel_slam.md)、[star_slam.md](../../docs/results/star_slam.md)、[modes.md](../../docs/results/modes.md)（两种模式与基线的对照）和 [comparison.md](../../docs/results/comparison.md)（四条序列上各模式的对照、地图复用）。Voxel-SLAM 不带地图时，在不丢消息、机器不过载的情况下每次结果相同；带 `--map` 时每次不同，空闲机器上也是（construction_seq2 在 seq1 的地图里 4 次：实时 0.099–0.141 m，最终轨迹在地图坐标系里 0.065–0.109 m），至少跑 2 次并报告范围；空闲机器上 FAST-LIO2 重复 5 次的范围是 0.044–0.046 m（construction_seq2）和 0.218–0.219 m（stadtgarten_seq2），小于约 0.5 cm 的差别不能当作真实差别。与基线有差别时，至少再跑一次再下结论，并报告每一次的数字。

## 6. 记录

在 `docs/progress.md` 记一条。结果要进文档时写明 `<run_id>`、上游 commit（`meta.json` 里有）和跑了几次。
