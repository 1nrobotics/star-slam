# star-slam

一套激光定位系统，结构类似 ORB-SLAM：用 FAST-LIO2 做跟踪，用 BALM 做局部建图和全局优化，再加回环和地图复用。上游算法来自港大 MARS 实验室，本仓库不改它们的代码。
仓库同时提供验证工具：一条命令在公开数据集上运行一个方法，并用检查点评测精度和性能。

| 部分 | 状态 |
|---|---|
| 跟踪：FAST-LIO2，在 [RTK-SLAM 数据集](https://rtk-slam-dataset.github.io)上验证 | 已完成，结果见 [docs/results/phase1.md](docs/results/phase1.md) |
| 局部建图、回环、全局优化、地图复用 | 设计中，见 [docs/system.md](docs/system.md) |
| 对标：lightning-lm、Voxel-SLAM | 计划中 |

下面的命令是目前能用的部分。

## 依赖

- 宿主机：Docker、git、Python ≥ 3.10
- ROS Noetic 只装在容器里，FAST_LIO 在容器内从 `third_party/` 的 submodule 源码编译

```bash
git clone --recursive <repo> && cd star-slam
python3 -m venv .venv && . .venv/bin/activate && pip install -e .[test]
export STAR_DATA_ROOT=~/star_data          # 默认值，数据不进仓库
```

## 用法

```bash
star build                                              # 构建 Docker 镜像
star fetch rtk_slam --seq construction_seq2             # 精简下载（只下 LiDAR/IMU/GNSS 所在的 chunk）
star run fast_lio --seq construction_seq2               # 1 倍速回放，输出到 $STAR_DATA_ROOT/runs/<run_id>/
star eval <run_id>                                      # 检查点误差，并与官方评测脚本交叉验证
star report <run_id> ...                                # 生成 Markdown 汇总表
star convert in.bag out_ros2 --livox v2                 # 数据转换工具，见 star convert -h
```

`--seq all` 会依次跑完全部 4 条序列；`--seq smoke` 跑 CI 用的 145 s 片段。

## 运行目录

| 文件 | 内容 |
|---|---|
| `traj_imu.tum` | IMU 位姿（FAST_LIO 世界系），时间戳为扫描结束时刻 |
| `frames/full{i}.pcd`、`frames/alidarPose.csv` | 逐帧点云（IMU 系）和位姿，格式按 BALM2 的输入要求 |
| `map.pcd` | 0.1 m 体素滤波后的地图 |
| `fast_lio/Log/fast_lio_time_log.csv`、`resources.csv` | 单帧耗时、CPU 和内存占用 |
| `eval/summary.json`、`eval/checkpoints.csv` | 检查点误差，以及与官方脚本的交叉验证结果 |
| `eval/traj_base_enu_rtk.tum` | 用对齐 A 换算到 ENU 后的底座中心轨迹 |
| `meta.json`、`fast_lio_config.yaml` | 本次运行实际用的配置、上游 commit 和镜像 ID |

## 评测方法

见 `star/eval/checkpoints.py` 开头的说明和 `docs/plan.md`。要点：

- **取点**：检查点处取静止时段内底座中心位姿的均值；底座中心由 IMU 位姿加杆臂得到
- **对齐 A**：SLAM 轨迹换算到天线位置后，与 RTK 固定解做 SE(3) 对齐
- **对齐 B**：用全部检查点做 SE(3) 对齐
- **交叉验证**：原样运行数据集自带的 `eval.py`。它算出的 SE3 误差，与我们在相同取点方式下的结果之差必须 ≤ 1 mm

## 许可证

本仓库采用 Apache-2.0。上游代码和数据集的许可证见 `docs/licenses.md`：FAST_LIO 是 GPL-2.0，数据集是 CC BY 4.0。
