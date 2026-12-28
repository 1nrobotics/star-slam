# star-slam

一套激光惯性定位系统和它的验证工具。两种模式，同一个启动文件、同一套输出话题：

| 模式 | 算法 | 给什么 |
|---|---|---|
| `slam` | 港大 MARS 的 Voxel-SLAM（里程计、局部 BA、回环、全局 BA，结构类似 ORB-SLAM） | 实时位姿；结束时给出全局优化后的轨迹和地图 |
| `lio` | FAST-LIO2 | 只有里程计：连续、不跳，没有回环 |

两个算法都是原样封装，不改上游代码。
一条命令在公开数据集上运行一个方法，并用全站仪检查点和 RTK 评测精度。

15 秒预告视频：[`star-slam-teaser.mp4`](https://github.com/1nrobotics/star-slam/releases/download/media/star-slam-teaser.mp4)（不进仓库，在 release `media` 的附件里）。画面由运行输出和结果报告里的数字渲染，**不是屏幕录像**：

- RTK-SLAM 的四格回放来自 `lio_construction_seq2_20261215d`、`lio_construction_seq1_20261215`、`lio_stadtgarten_seq2_20261215c`、`lio_stadtgarten_seq1_idle_20261215` 的 `map.pcd`、`eval/traj_base_enu_rtk.tum` 和 `eval/checkpoints.csv`（RTK-SLAM 数据集，CC BY 4.0；画面是我们对数据的处理结果）。
- TudoRun 只画了 [docs/results/tudorun.md](docs/results/tudorun.md) 里的数字，没有渲染它的点云、轨迹或真值（数据集是 AGPL-3.0，范围没有确认）。
- lightning-lm 的柱子是 [docs/lightning_lm_notes.md](docs/lightning_lm_notes.md) 里的探查数字（前端，上游默认参数，各跑 1 次，不是正式结果）；FAST-LIO2 有多次运行的取最大值。
- 配音是**合成语音，不是真人录音**：Kokoro v1.0 多语言模型（Apache-2.0）的 `zm_yunjian` 声音，用 sherpa-onnx 在本机离线生成。一共 5 句，说的是画面上已有的内容：「star slam，激光惯性定位系统。」「四条手持序列，检查点误差四到四十六厘米。」「四足机器人上，最终误差不到一厘米。」（指 `slam` 的最终轨迹，5–9 mm；`lio` 是 19–31 mm，TudoRun08 失败）「对标 lightning L M，一条崩溃，其余误差更大。」（和 FAST-LIO2 比）「公开数据，离线回放。」
- 1920×1080，15.0 s，1.7 MB，sha256 开头 `ee781da597491362`（无配音的第一版是 `7fe98ab0f44a89bc`，画面逐帧相同）。渲染和配音的脚本是一次性的，不在仓库里。

| 文档 | 内容 |
|---|---|
| [docs/system.md](docs/system.md) | 系统设计：模块、接口、运行流程、`star` 建图和定位的流程图与异常处理、已知限制 |
| [docs/modes.md](docs/modes.md) | 两种模式的差别、统一接口（话题、TF、服务） |
| [docs/real_robot.md](docs/real_robot.md) | 真机实验说明（只用 bag 排演过，没有接过传感器） |
| [docs/results/tudorun.md](docs/results/tudorun.md) | 四足机器人上的 Mid-360 公开数据（TudoRun，动捕真值）上两种模式的结果 |
| [docs/results/m3dgr.md](docs/results/m3dgr.md) | 真实长走廊（M3DGR，只有首尾真值）上三种模式和地图定位的结果：一条能过，一条失败 |
| [docs/results/lio_summary.md](docs/results/lio_summary.md) | `lio` 模式（FAST-LIO2）在全部跑过的数据上的结果汇总，和讲解视频的链接 |
| [docs/results/comparison.md](docs/results/comparison.md) | 各模式在四条序列上的精度对比，包括带旧地图定位 |
| [docs/voxel_slam_issues.md](docs/voxel_slam_issues.md) | Voxel-SLAM 的问题：反复初始化、中途重置、不闭环 |
| [docs/lightning_lm_notes.md](docs/lightning_lm_notes.md) | lightning-lm 对标：核实结果和探查数字（不是正式结果）。它不集成进系统，只用来对比评估 |
| [docs/map_reuse.md](docs/map_reuse.md) | 先建图、再在图里定位：Voxel-SLAM 能做到什么，怎么用，怎么评测 |
| [docs/mapping_failure.md](docs/mapping_failure.md) | `star` 建图时里程计失败怎么判断、怎么挡在地图外面 |
| [docs/star_nav_integration.md](docs/star_nav_integration.md) | 和 star-nav 联动：输出接口、用数据集回放验证规划器的结果、仿真闭环的方案（还没有做） |
| [docs/map_localization.md](docs/map_localization.md) | `star` 模式存地图和在固定地图上定位：设计和用法；结果在 [docs/results/map_localization.md](docs/results/map_localization.md) |
| [docs/results/modes.md](docs/results/modes.md) | 两种模式经统一接口的验证结果，与基线对照 |
| [docs/results/voxel_slam.md](docs/results/voxel_slam.md) | 精度报告：Voxel-SLAM、FAST-LIO2 和 RTK 的对比 |
| [docs/results/phase1.md](docs/results/phase1.md) | FAST-LIO2 的验收结果 |
| [docs/results/star_slam.md](docs/results/star_slam.md) | 精度报告：自己的后端 `star_slam`（FAST-LIO2 + BALM2 + 回环），以及 HBA |
| [docs/routes.md](docs/routes.md) | 路线调研：FAST-LIO2 + BALM 自己搭后端的方案，和实际做下来的结果 |

RTK-SLAM 数据集上的结果（检查点上的 3D 均方根误差 [m]；括号里是运行次数，没写的是 1 次）：

| 序列 | `lio`（FAST-LIO2） | `slam`（Voxel-SLAM）实时 | `slam` 最终 | `slam --map` 最终，在另一条序列的地图坐标系里 |
|---|---|---|---|---|
| construction_seq1 | 0.214（0.059） | 0.228（0.050） | 0.229（0.056） | 0.301（0.080） |
| construction_seq2 | 0.043–0.048（3 次） | 0.050 | 0.040 | 0.120–0.135（0.065–0.109）（4 次） |
| stadtgarten_seq1 | 0.389（2 次，相同） | 0.459 | 0.455 | 0.902 |
| stadtgarten_seq2 | 0.214 | 0.179 | 0.145 | 0.129 |

- 前三列是全部检查点做 SE(3) 对齐后的误差（对齐 B，和数据集官方脚本对过数）。最后一列不对新序列做拟合，坐标系取自地图那次运行（对齐 M，没有官方脚本可对）。
- construction 两行括号里的数是不让检查点 MS0004 参与时的结果：construction_seq1 的这个点真值时间戳有问题，评测规程没有改，两种都列。
- Voxel-SLAM 没有「只定位」的模式，`--map` 是多会话建图：读入旧地图，再完整跑一遍 SLAM 并和旧图接上。
- 全部运行、带地图时实时轨迹的结果、RTK 自己的精度、没有做的事：[docs/results/comparison.md](docs/results/comparison.md)。

机器人上的 Mid-360（公开数据集 TudoRun：Unitree Go2 四足机器人，动捕真值，8 条室内序列，10 Hz 扫描，每条 1 次运行）：和动捕轨迹比的位置 RMSE，`slam` 最终轨迹 0.005–0.009 m、实时 0.008–0.030 m，8 条都是一次初始化成功；`lio` 在 7 条上是 0.019–0.031 m，在 TudoRun08 上失败（1.04 m，重复 1 次相同；这条录像里 IMU 有 0.2 s 左右的空档）。口径和上表不同（没有官方脚本），两边的数字不能直接比。见 [docs/results/tudorun.md](docs/results/tudorun.md)。

**长走廊里目前不可靠**（公开数据集 M3DGR，轮式机器人，2 条走廊序列，只有首尾真值）：Corridor01 首尾误差 `lio` 0.11 m、`star` 0.04 m、`slam` 1.25 m；Corridor02 三种模式都走不完：FAST-LIO2 沿走廊打滑（`lio` 和 `star` 5 次运行里 4 次发散、1 次偏 59 m），`slam` 反复重置。2026-12-25 起 `star` 建图会发现这种情况，报错停止，打滑的部分不进地图（2 次都是）。带地图定位时 `star` 也会跟着走偏，约 3 m 时报 `lost`（没有打滑的长走廊里也会报），走出走廊以后不一定找得回来。见 [docs/results/m3dgr.md](docs/results/m3dgr.md)。

`star_slam` 是我们自己的后端（`ros/star_slam`），接在未修改的 FAST-LIO2 后面。两条验收序列上是 0.043–0.047 和 0.228–0.235 m（2 次；FAST-LIO2 0.044–0.046 和 0.218–0.219 m），没有超过 FAST-LIO2，目前是实验性的。建图时 FAST-LIO2 的里程计失败（IMU 断开超过 0.2 s、位姿跳变、长走廊里约束不住等）就报错停止，只保留失败前的地图，见 [docs/mapping_failure.md](docs/mapping_failure.md)。

## 依赖

- 宿主机：Docker、git、Python ≥ 3.10
- ROS Noetic 只装在容器里，Voxel-SLAM 和 FAST_LIO 在容器内从 `third_party/` 的 submodule 源码编译

```bash
git clone --recursive <repo> && cd star-slam
python3 -m venv .venv && . .venv/bin/activate && pip install -e .[test]
export STAR_DATA_ROOT=~/star_data          # 默认值，数据不进仓库
```

## 用法

```bash
star build                                              # 构建 Docker 镜像
star fetch rtk_slam --seq construction_seq2             # 精简下载（只下 LiDAR/IMU/GNSS 所在的 chunk）
star run slam --seq construction_seq2                   # slam 模式，1 倍速回放，输出到 $STAR_DATA_ROOT/runs/<run_id>/
star run lio --seq construction_seq2                    # lio 模式
star run slam --seq construction_seq2 --map <slam 运行>  # 读入那次运行保存的地图，在里面找回环（多会话），见 docs/map_reuse.md
star run slam --seq stadtgarten_seq2 --start 20         # 从 bag 的第 20 s 起播（查初始化问题用）
star run slam --bag my.bag                              # 自己录的 bag（没有真值，不能 star eval）
star fetch tudorun --seq TudoRun01                      # 四足机器人上的 Mid-360 + 动捕真值，见 datasets/tudorun/README.md
star fetch m3dgr --seq Corridor01 Corridor02            # 真实长走廊，轮式机器人上的 Mid-360，见 datasets/m3dgr/README.md
python -m star.eval.ends <run_id> --seq Corridor01      # M3DGR 的首尾误差（只打印）
python -m star.eval.ate <run_id> --gt <真值.tum> --lever X Y Z   # 和真值轨迹比位置误差（诊断，只打印）
star live slam                                          # 接实时传感器，Ctrl-C 结束并导出，见 docs/real_robot.md
star run voxel_slam --seq construction_seq2             # 基线：不经过统一接口，直接读上游输出
star run fast_lio --seq construction_seq2               # 同上
star run star --seq construction_seq2                   # star 模式：FAST-LIO2 + 自己的后端（R2），见 docs/star_slam_node.md
star refine hba <run_id>                                # 对一次运行做离线全局 BA（HBA），结果不稳定，见报告
star eval <run_id>                                      # 检查点误差、RTK 对比，并与官方评测脚本交叉验证
star report <run_id> ...                                # 生成 Markdown 汇总表
star convert in.bag out_ros2 --livox v2                 # 数据转换工具，见 star convert -h
star convert in_ros2 out.bag --rename /robot1/livox/imu:/livox/imu --livox-merge 3   # 话题改名；30 Hz 的扫描合成 10 Hz
```

`--seq all` 会依次跑完全部 4 条序列；`--seq smoke` 跑 CI 用的 145 s 片段。

在机器人上（容器内）启动的是同一个文件：`roslaunch star_slam star_slam.launch mode:=slam|lio|star config:=<配置>`（`star` 另加 `backend_config:=<后端配置>`），输出 `/star_slam/odometry`、`/star_slam/cloud_registered`、TF `world → imu`、`/star_slam/status` 和服务 `/star_slam/finish`。

## 运行目录

| 文件 | 内容 |
|---|---|
| `traj_imu.tum` | 实时轨迹：IMU 位姿（方法自己的世界系），时间戳为扫描结束时刻（`star live slam` 例外：是发布时刻） |
| `traj_final.tum` | 最终轨迹：全局优化之后的位姿（Voxel-SLAM、star_slam、HBA 精修有） |
| `traj_fast_lio.tum`、`traj_local.tum`、`star_slam/` | star_slam：同一次运行里 FAST-LIO2 的原始轨迹、只经过局部 BA 的轨迹，以及关键帧、回环和耗时记录 |
| `frames/full{i}.pcd`、`frames/alidarPose.csv` | FAST-LIO2：逐帧点云（IMU 系）和位姿，格式按 BALM2 的输入要求 |
| `voxel_slam/session*/`、`voxel_slam/edge.txt` | Voxel-SLAM 自己写出的逐帧点云、`alidarState.txt` 和回环边。这个目录就是可以用 `--map` 读入的地图；带 `--map` 的运行里还有旧地图的副本 |
| `map.pcd` | 0.1 m 体素滤波后的地图 |
| `fast_lio/Log/fast_lio_time_log.csv`、`resources.csv` | 单帧耗时、CPU 和内存占用 |
| `eval/summary.json`、`eval/checkpoints.csv` | 实时轨迹的检查点误差、RTK 基线，以及与官方脚本的交叉验证结果 |
| `eval_final/` | 同上，针对最终轨迹 |
| `eval_map_final/`、`eval_map/` | 带 `--map` 的运行：在旧地图坐标系里的检查点误差（对齐 M），最终轨迹和实时轨迹 |
| `eval/traj_base_enu_rtk.tum` | 用对齐 A 换算到 ENU 后的底座中心轨迹 |
| `run_info.json` | 位姿数、每条轨迹的路径长度、首尾距离和最大单步位移 |
| `raw.bag`、`record.bag` | `star live`：原始传感器数据（`--record-raw`）和接口话题的录像 |
| `meta.json`、`<方法>_config.yaml` | 本次运行实际用的配置、上游 commit 和镜像 ID |

## 评测方法

见 `star/eval/checkpoints.py` 开头的说明和 `docs/plan.md`。要点：

- **取点**：检查点处取静止时段内底座中心位姿的均值；底座中心由 IMU 位姿加杆臂得到
- **对齐 A**：SLAM 轨迹换算到天线位置后，与 RTK 固定解做 SE(3) 对齐
- **对齐 B**：用全部检查点做 SE(3) 对齐
- **RTK 基线**：RTK 固定解自己在检查点上的误差（杆臂方向借用对齐后的 SLAM 姿态）
- **交叉验证**：原样运行数据集自带的 `eval.py`。它算出的 SE3 误差，与我们在相同取点方式下的结果之差必须 ≤ 1 mm

## 许可证

本仓库的 Python 工具采用 Apache-2.0（根目录 `LICENSE`）；`ros/star_slam` 链接了 BALM，按 GPL-2.0（`ros/star_slam/LICENSE`）。上游代码和数据集的许可证见 `docs/licenses.md`：Voxel-SLAM、FAST_LIO、BALM 和 HBA 是 GPL-2.0，RTK-SLAM 数据集是 CC BY 4.0，TudoRun 是 AGPL-3.0，M3DGR 的仓库是 MIT（是否覆盖数据没有写明）。
