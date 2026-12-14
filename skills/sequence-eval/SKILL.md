---
name: sequence-eval
description: 在 RTK-SLAM 数据集的一条序列（或 smoke 片段）上跑一个 SLAM 方法并评测检查点误差，判断这次结果是否可信。改了 docker/、configs/、patches/、submodule 或评测代码之后用它；要给出某条序列的精度和性能数字时也用它。
---

# 跑一条序列并评测

所有命令在仓库根目录、已激活 `.venv` 的环境下运行。数据和结果在 `$STAR_DATA_ROOT`（默认 `~/star_data`）。

序列名：`construction_seq2`、`stadtgarten_seq2`（两条验收序列），`smoke`（145 s 片段，561 MB，日常检查用）。

## 1. 构建镜像

```bash
star build
```

改了 `docker/`、`patches/` 或 submodule 之后必须重做。完成标志：命令返回 0。

## 2. 取数据

```bash
star fetch rtk_slam --clip smoke                 # smoke 片段
star fetch rtk_slam --seq construction_seq2      # 完整序列（精简下载）
```

已下载过会校验后跳过。完成标志：返回 0，sha256 校验通过。完整序列是 10–30 GB 原始数据的精简版，下载前确认磁盘空间。

## 3. 运行

```bash
star run voxel_slam --seq smoke     # 主系统
star run fast_lio --seq smoke       # 对比方法
star run star_slam --seq smoke      # FAST-LIO2 + 自己的后端（实验性）
```

按 1 倍速回放，耗时等于数据时长（smoke 约 2.5 分钟，验收序列 10–15 分钟）。命令最后打印 `run directory: .../<run_id>`。

完成标志：运行目录里有 `traj_imu.tum`、`frames/alidarPose.csv` 和 `meta.json`。位姿帧数应接近 LiDAR 帧数（smoke：1423 / 1428）。帧数明显偏少时先看 `fast_lio.log`，不要直接重跑。

Voxel-SLAM 的完成标志：`traj_imu.tum`（实时）、`traj_final.tum`（最终）和 `meta.json`；`run_info.json` 里 `state_file_written` 为 true。初始化失败会重置重来，这段时间没有位姿（smoke：重置 4 次，1375 / 1428 帧；stadtgarten_seq2：重置 17 次，8454 / 9216 帧），日志在 `voxel_slam.log`。

star_slam 的完成标志：`traj_imu.tum`、`traj_fast_lio.tum`、`traj_final.tum` 和 `star_slam/keyframes.txt`；`run_info.json` 里 `star_slam_odometry_received` 等于 `odometry_received`。比较后端有没有用时，拿同一次运行的 `eval_fast_lio` 和 `eval_final` 比，不要和另一次 FAST-LIO2 运行比。只想重跑后端时用 `star run star_slam --replay <带 record.bag 的 run>`（原运行要加 `--keep-record`）。回放的输入相同，结果就完全相同；比较两次回放前先确认两边的 `star_slam_odometry_received` 相等（少收一条，关键帧就整体错开一帧，局部 BA 的结果会差约 0.005 m）。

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

## 5. 与基线比较

基线数字在 [docs/results/phase1.md](../../docs/results/phase1.md)、[voxel_slam.md](../../docs/results/voxel_slam.md) 和 [star_slam.md](../../docs/results/star_slam.md)。空闲机器上 FAST-LIO2 重复 5 次的范围是 0.044–0.046 m（construction_seq2）和 0.218–0.219 m（stadtgarten_seq2），小于约 0.5 cm 的差别不能当作真实差别。与基线有差别时，至少再跑一次再下结论，并报告每一次的数字。

## 6. 记录

在 `docs/progress.md` 记一条。结果要进文档时写明 `<run_id>`、上游 commit（`meta.json` 里有）和跑了几次。
