# TudoRun 数据集核实记录

核实日期：2026-12-17。机器人上装着 Mid-360 的公开数据，用来回答「我们的系统在真机的 Mid-360 上怎么样」。结果在 [docs/results/tudorun.md](../../docs/results/tudorun.md)。

来源缩写：
- **HF** = https://huggingface.co/datasets/ASIG-Lab/RESPLE-Dataset（数据集卡片 + 文件列表），revision `a1ee9e53d2a886e73a7449b9c88506609668e6eb`
- **REPO** = https://github.com/ASIG-X/RESPLE，核实时为 commit `8a9cb849`（只读了 README 和配置，没有用它的代码）
- **README-DS** = 数据集里的 `TudoRun/readme.txt`
- **BAG** = 下载全部 8 条序列后自己读 bag 得到的

标 **[未核实]** 的条目没有独立的来源可以核对。

## 1. 是什么

| 事项 | 结果 | 来源 |
|---|---|---|
| 平台 | Unitree Go2 四足机器人，上面装 1 个 Livox Mid-360 | REPO |
| 内容 | 8 条室内序列，「dynamic motions」。TudoRun01–03 全程在动捕场地里；04–08 从场地出发，走进没有动捕的大厅，再回到场地 | REPO |
| 真值 | Qualisys 动捕（8 个相机，被动标记点），只在场地内有 | REPO |
| 论文 | Cao, Talbot, Li, "RESPLE: Recursive Spline Estimation for LiDAR-Based Odometry", IEEE RA-L 10(10):10666–10673, 2025。TudoRun 是 2025-09 作为补充数据发布的 | REPO |
| 录制时间 | 2025-04-25（bag 里的时间戳） | BAG |

## 2. 许可证

| 对象 | 许可证 | 来源 |
|---|---|---|
| 数据集 | **AGPL-3.0**（卡片元数据 `license: agpl-3.0`） | HF |
| RESPLE 代码 | GPL-3.0 | REPO |

- 数据只下载到 `$STAR_DATA_ROOT/tudorun/`，不进仓库，也不再分发。本仓库里只有下载地址、文件大小和 sha256（`manifest.yaml`）。
- AGPL 是软件许可证，用在数据上时「衍生作品」指什么没有定论。如果以后要分发这些数据的片段、转换后的 bag 或者用它渲染的视频，先确认。**[未核实]**
- RESPLE 的代码没有用到，也没有复制。读了它的 `config_tudorun01.yaml`，只为了核对外参（第 4 节）。

## 3. 下载和转换

```
star fetch tudorun --seq TudoRun01          # 或 --seq all（5.6 GB，转换后另占 11 GB）
```

- 不需要申请权限。从 Hugging Face 实际下载过一次 TudoRun01（临时的 `STAR_DATA_ROOT`）：校验通过，转换出的两个 bag 和评测用的逐字节相同。按 `manifest.yaml` 里的 revision 下载 `<序列>/<序列>.db3`、`metadata.yaml`、`GT/<序列>_gt.txt` 和 `readme.txt`，校验大小和 sha256，放在 `$STAR_DATA_ROOT/tudorun/raw/`。
- bag 是 ROS2 的 sqlite3 格式。转成两个 ROS1 bag，放在 `$STAR_DATA_ROOT/tudorun/bags/`：

| 文件 | 内容 |
|---|---|
| `<序列>.bag` | 只留雷达和 IMU 两个话题，改名为 `/livox/lidar`、`/livox/imu`。扫描按录制时的样子，30 Hz |
| `<序列>.10hz.bag` | 同上，另外每 3 个连续的扫描合成 1 个（`star convert --livox-merge 3`），10 Hz |

- 改名的原因：Voxel-SLAM 只在话题名正好是 `/livox/imu` 时才把以 g 为单位的加速度换成 m/s²（[docs/real_robot.md](../../docs/real_robot.md) 第 2 节）。原话题带 `/robot1` 前缀。
- 合成 10 Hz 的原因：我们的配置和真机说明都按驱动的 `publish_freq 10` 写的。合成后的扫描用第一个扫描的消息头和 `timebase`，每个点的时间改成相对第一个消息头。这和驱动按 10 Hz 发出来的应该一样，但**没有同一段数据的两种录像可以对比**。**[未核实]**
- 别的都不改：点、反射率、`tag`、`line` 原样，加速度还是 g，时间戳原样。动捕的两个话题（`/markers`、`/rigid_bodies`）不进转换后的 bag。

## 4. 传感器数据（BAG）

| 事项 | 结果 |
|---|---|
| `/robot1/livox/lidar` | `livox_ros_driver2/msg/CustomMsg`，**30 Hz**（间隔 30–37 ms，没有丢帧），每个扫描约 6600 个点，`frame_id` `livox_frame`，`line` 0–3 |
| 扫描之间 | 首尾相接：下一个扫描的消息头时间 − 这个扫描最后一个点的时间在 −0.45 到 +0.69 ms 之间（TudoRun01）。扫描内部的点不按时间排序 |
| `/robot1/livox/imu` | `sensor_msgs/msg/Imu`，200 Hz，**加速度单位是 g**（静止时模长 0.992–0.993） |
| 安装方向 | 静止时加速度约 (−0.02, 0.01, 0.99) g：雷达正放 |
| 时间戳 | 雷达和 IMU 的消息头时间都是 Unix 时间，和 bag 的接收时间差 0–40 ms |
| 外参 | 数据集没有给标定文件。用的是 Mid-360 内置 IMU 的出厂值，和我们 RTK-SLAM 的配置相同：雷达在 IMU 系里 (−0.011, −0.02329, 0.04412) m，无旋转。REPO 的 `config_tudorun01.yaml` 里 `t_lb: [0.011, 0.02329, -0.04412]`、`q_lb` 是单位四元数，代码里 `t_bl = q_lb⁻¹ · (−t_lb)`，两者一致 |

每条序列：

| 序列 | 时长 [s] | 扫描数 | IMU 条数 | 开头静止 | IMU 间隔 > 15 ms 的次数（最大） |
|---|---|---|---|---|---|
| TudoRun01 | 51.5 | 1545 | 10303 | 5 s 以上 | 0（6 ms） |
| TudoRun02 | 78.6 | 2359 | 15724 | 5 s 以上 | 0（6 ms） |
| TudoRun03 | 91.5 | 2744 | 18291 | **不到 1 s** | 0（7 ms） |
| TudoRun04 | 211.9 | 6357 | 40361 | 5 s 以上 | 317（80 ms） |
| TudoRun05 | 223.7 | 6710 | 42625 | 5 s 以上 | 333（66 ms） |
| TudoRun06 | 282.5 | 8476 | 54145 | 5 s 以上 | 420（86 ms） |
| TudoRun07 | 207.0 | 6211 | 39410 | 5 s 以上 | 310（74 ms） |
| TudoRun08 | 280.4 | 8411 | 52943 | 约 2 s | 419（**270 ms**） |

- **TudoRun04–08 的 IMU 有丢失**：平均 189–192 Hz（01–03 是 200.0 Hz），每条 310–420 处间隔超过 15 ms，合计 12–18 s 的时间里没有 IMU。TudoRun08 最后 90 s 里有 6 处 190–270 ms 的空档。雷达没有丢帧。这是录像本身的情况，我们没有补。
- 运动：走起来以后角速度平均 0.6–1.2 rad/s、最大 3.0–5.7 rad/s，加速度模长的标准差 0.55–0.72 g（四足步态的冲击）。

## 5. 真值（BAG + README-DS）

| 事项 | 结果 |
|---|---|
| 文件 | `GT/<序列>_gt.txt`，TUM 格式（`t x y z qx qy qz qw`），100 Hz，标记点被挡住时有空档 |
| 场地 | 约 7.7 m × 4.0 m（真值的范围），高度变化 0.14–0.21 m（TudoRun08 是 0.51 m） |
| 被测点 | README-DS：「please apply the following translation vector to your estimate (LiDAR): t_L_gt: [-0.067, -0.043, -0.045]」。我们理解为**被测点在雷达系里的坐标**，所以在我们输出的位姿（IMU 系）里是 (−0.011, −0.023, 0.044) + t_L_gt = **(−0.078, −0.066, −0.001) m** |
| 这个理解对不对 | REPO 的代码里没有用到 `t_L_gt`，没有第二个来源。用数据核对：在 `slam_TudoRun01_10hz_20261217` 上把杠杆臂当未知数拟合，得到 (−0.077, −0.068, −0.002)，和上面差 2 mm 以内；取 0 时 RMSE 0.096 m，取反号时 0.191 m，按上面取时 0.005 m。所以符号和坐标系是对的 |
| 时间 | 真值的时间戳和雷达、IMU 是同一种 Unix 时间。怎么同步的没有说明 **[未核实]**。把位姿的时间整体挪 ±10 ms，RMSE 从 0.005 m 变成 0.007–0.009 m，0 最小，所以没有看得出来的钟差。评测时不加偏移（REPO 的配置里也是 `lidar_time_offset: 0.0`） |
| 姿态 | 真值里的四元数是动捕刚体的姿态，刚体坐标系和雷达的关系没有给。**只用位置，不评姿态** |
| 精度 | REPO 对 HelmDyn（20 个相机）写「submillimeter」，对 TudoRun（8 个相机）没有写 **[未核实]** |

真值覆盖：

| 序列 | 真值条数 | 有真值的时间 [s] | 最长空档 [s] | 有真值部分的路程 [m] |
|---|---|---|---|---|
| TudoRun01 | 4159 | 41.6 | 8.3 | 21.7 |
| TudoRun02 | 6787 | 68.1 | 4.0 | 44.5 |
| TudoRun03 | 7970 | 80.0 | 5.7 | 61.6 |
| TudoRun04 | 6334 | 63.5 | 142.6 | 43.1 |
| TudoRun05 | 7334 | 73.6 | 136.5 | 50.3 |
| TudoRun06 | 7912 | 79.2 | 179.8 | 56.7 |
| TudoRun07 | 6550 | 65.6 | 137.8 | 49.8 |
| TudoRun08 | 9291 | 93.0 | 184.4 | 54.3 |

## 6. 怎么评测

没有官方评测脚本，论文用的口径在 REPO 里也没有代码。我们用的是轨迹评测里通常的做法（`python -m star.eval.ate`，只打印，不属于 `star eval` 的规程）：

1. 位姿加上第 5 节的杠杆臂，得到被测点的位置；
2. 真值按位姿的时间戳线性插值；前后两条真值相隔超过 50 ms 的位姿不参与；
3. 对全部配对点拟合一个刚体变换（不带尺度），报告剩下的距离的 RMSE、中位数、最大值。

对 TudoRun04–08 另外给一个数：只用**出场地之前**的位姿拟合变换，看**回到场地之后**的位置差多少。这是在大厅里走的那一段累积下来的误差。

和 `evo_ape`（evo 1.38.3，`-a`）在同一批配对点上对过：`slam_TudoRun01_10hz_20261217` 的两条轨迹，RMSE、均值、中位数、最大值都一致到 10⁻⁶ m。这只说明对齐和统计没有算错；配对、杠杆臂和插值是我们自己的，没有别人的实现可以对。

## 7. 没核实的

- 第 2 节：AGPL-3.0 用在数据上的范围。
- 第 3 节：3 个 30 Hz 扫描合成的 10 Hz 扫描和驱动直接按 10 Hz 发的是否逐点相同。
- 第 5 节：动捕和雷达的时间怎么同步；TudoRun 的动捕精度；真值刚体坐标系的朝向。
- 驱动的版本和配置（`publish_freq` 看起来是 30）；机器人上雷达的安装位置。
- 04–08 的 IMU 为什么丢。

## 8. 看过但没有用的数据

| 数据 | 平台 | 没有用的原因 |
|---|---|---|
| IILABS 3D（INESC TEC） | 麦克纳姆轮底盘，Mid-360 + OptiTrack 真值，CC BY-SA 4.0，ROS1 bag | 可以用，留作第二个数据。雷达是 `PointCloud2`，要先确认每个点有没有时间字段 |
| HR²-KILO | Unitree G1 人形，`CustomMsg` | 没有写数据的许可证，没有写真值 |
| M3DSS | 四足 | 要用带提取码的网盘下载；消息类型没有写 |
