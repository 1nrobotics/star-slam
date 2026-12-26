# 真机实验说明

2026-12-15。怎么把 `slam` / `lio` 两种模式接到真实传感器上跑，怎么判断结果。接口和两种模式的差别见 [modes.md](modes.md)。

## 0. 先说清楚：哪些验证过，哪些没有

**这份说明没有在我们自己的任何真机上跑过。** 我们手里没有传感器，下面每一条的依据写在表里。2026-12-17 起多了一类：别人的机器人上录的公开数据，离线回放。

| 内容 | 依据 |
|---|---|
| `star live` 能接上另一个进程发来的数据，Ctrl-C 后收尾、导出 | 排演过：另一个容器用 `rosbag play` 当「传感器」，墙上时钟，两种模式各 1 次（第 5 节） |
| 两个上游能直接收 `livox_ros_driver2/CustomMsg`，加速度单位是 g 也能用 | 排演过：把数据集片段改写成这种格式再跑（第 5 节）。发消息的是 `rosbag play`，**不是驱动本身** |
| 两种模式在机器人上的 Mid-360 的录像上能用，默认配置不用改 | 公开数据集 TudoRun（Unitree Go2 四足机器人 + Mid-360，动捕真值），8 条序列离线回放：`slam` 8 条都正常（最终轨迹位置 RMSE 0.005–0.009 m），`lio` 7 条正常、1 条失败。见 [results/tudorun.md](results/tudorun.md)。是别人的机器人、别人的驱动设置（30 Hz，我们合成 10 Hz 后跑），**不是实时接传感器** |
| **长走廊里不可靠** | 公开数据集 M3DGR（轮式机器人 + Mid-360），2 条走廊序列离线回放：一条三种模式都能跑完，另一条都失败。`star` 带地图定位时，走廊里约束不住几秒以后会报 `lost`（没有打滑也会报），那时可能已经偏了约 3 m；`lost` 时照样发布位姿，**不能用来导航**。见 [results/m3dgr.md](results/m3dgr.md) |
| 驱动的话题名、消息类型、单位、时间戳规则 | 读 `livox_ros_driver2` 源码（master `2144554`），没有接硬件验证。TudoRun 的录像（驱动第 2 版录的）和读到的一致：`CustomMsg`、加速度单位 g、IMU 200 Hz |
| 雷达出厂 IP 是 `192.168.1.1XX`、IMU 是 200 Hz | 只是印象，没有查到出处。以雷达标签和 `rostopic hz` 为准 |
| 机载电脑的算力够不够 | 没测。我们只在一台 20 核 x86 台式机上跑过；镜像没有在 ARM（Jetson 等）上构建过 |

硬件按 **Livox Mid-360 + 它内置的 IMU** 写，因为这是唯一有数据验证过的配置（RTK-SLAM、TudoRun 和 M3DGR 三个数据集都是这个传感器）。别的雷达要先做第 3 节的配置和第 5 节的排演。

## 1. 需要什么

| 项目 | 要求 |
|---|---|
| 传感器 | Livox Mid-360，网线直连或经交换机接到电脑 |
| 电脑 | Docker；`star-slam:dev` 镜像（`star build`）；本仓库和 `.venv` |
| 驱动 | `livox_ros_driver2`（ROS1 Noetic 下构建）。**我们的镜像里没有**，见第 2 节 |
| 磁盘 | `--record-raw` 时原始数据约 220 MB/分钟（Mid-360，10 Hz） |

## 2. 驱动

`livox_ros_driver2`（MIT）和它依赖的 Livox-SDK2（MIT）目前不在我们的镜像里。加进去等于新增一个上游，需要你确认（第 9 节）。在那之前，驱动跑在机器人自己的 ROS1 环境里，或者一个单独的 ROS Noetic 容器里（`--network host`）。

构建（按驱动的 README）：先装 Livox-SDK2（`cmake .. && make && sudo make install`），再在 catkin 工作空间的 `src/livox_ros_driver2` 里执行 `./build.sh ROS1`。

设置：

| 位置 | 项目 | 值 |
|---|---|---|
| `config/MID360_config.json` | `host_net_info` 里的 4 个 IP | 电脑连雷达那个网口的 IP（文件默认 `192.168.1.5`） |
| 同上 | `lidar_configs[0].ip` | 雷达的 IP（文件默认 `192.168.1.12`，必须改成实际的） |
| `launch_ROS1/msg_MID360.launch` | `xfer_format` | `1`（Livox 自定义消息，带逐点时间）。这个文件的默认值就是 1。**不要用 `rviz_MID360.launch`**，它发的是 `PointCloud2` |
| 同上 | `publish_freq` | `10.0`（默认）。不要调高：在 30 Hz 的录像上 `slam` 的初始化要试 2–7 次，开头就在动的一条 29 s 后才有位姿（[results/tudorun.md](results/tudorun.md) 第 4 节） |
| 同上 | `multi_topic` | `0`（默认）。设成 1 话题名会带上 IP 后缀 |

启动后检查（没有装 ROS 的电脑可以借我们的镜像执行，命令前加 `docker run --rm --network host star-slam:dev`）：

| 命令 | 应该看到 |
|---|---|
| `rostopic hz /livox/lidar` | 约 10 Hz |
| `rostopic hz /livox/imu` | 约 200 Hz，而且稳定。IMU 断 0.2 s 左右，两种模式的位姿都会跳，`lio` 可能回不来（[results/tudorun.md](results/tudorun.md) 第 3 节） |
| `rostopic info /livox/lidar` | 类型 `livox_ros_driver2/CustomMsg` |
| `rostopic echo -n 1 /livox/imu/linear_acceleration` | 静止时模长约 **1**（单位是 g，驱动不换算）。约 9.8 也可以，见下 |
| `rostopic echo -n 1 /livox/imu/header/stamp` 和 `date +%s` | 见第 4 节 |

加速度单位：两个上游都能处理 g。FAST-LIO2 用静止时的模长归一（`IMU_Processing.hpp:266`），g 和 m/s² 都行。Voxel-SLAM 只在**话题名正好是 `/livox/imu`** 且模长 < 2 时才乘 9.8（`ekf_imu.hpp:202`）：所以 `slam` 模式下不要给 IMU 话题改名或加命名空间；改了名，加速度会被当成 m/s²，结果是错的。

消息类型：两个上游订阅的是第 1 版驱动的 `livox_ros_driver/CustomMsg`。第 2 版的字段完全相同，ROS1 建立连接时只比对消息定义的 md5，所以不改上游也能收到。这一点用改写过的 bag 验证过，没有用真驱动验证。

已经录好的数据不符合上面的设置时（话题带命名空间、扫描不是 10 Hz），离线跑之前先改写，不用改配置：

```bash
star convert <录像> <输出>.bag --topics /robot1/livox/lidar /robot1/livox/imu \
    --rename /robot1/livox/lidar:/livox/lidar /robot1/livox/imu:/livox/imu --livox-merge 3
```

`--livox-merge 3` 把每 3 个连续的扫描合成 1 个（30 Hz → 10 Hz）。TudoRun 就是这样处理的；合成出来的扫描和驱动直接按 10 Hz 发的是否逐点相同没有核对过。

## 3. 配置文件

Mid-360 + 内置 IMU：直接用默认配置（`configs/rtk_slam/voxel_slam_mid360.yaml`、`fast_lio_mid360.yaml`）。里面的外参是雷达和它内置 IMU 之间的值（Livox 手册），和雷达怎么装在机器人上无关。

别的传感器：复制一份到 `configs/<机器人>/`，用 `--config` 指定，每个改动的参数按 AGENTS.md 标来源。至少要核对：

| 参数 | 说明 |
|---|---|
| `lid_topic`、`imu_topic` | 实际的话题名 |
| `lidar_type`、`scan_line`、`blind` | 雷达型号 |
| `extrinsic_T` / `extrinsic_R`（FAST-LIO2），`extrinsic_tran` / `extrinsic_rota`（Voxel-SLAM） | 雷达在 IMU 系下的位姿。外置 IMU 时必须自己标定，这个值错了两种模式都会漂 |
| `time_sync_en`、`time_offset_lidar_to_imu`（FAST-LIO2） | 雷达和 IMU 不是同一个时钟时才需要 |

Voxel-SLAM 配置里的 `save_path`、`bagname` 和 `is_save_map` 不要改，导出程序按这几个值找文件。

位姿是 **IMU 的位姿**。要机器人本体（`base_link`）的位姿，需要 IMU 到本体的外参，由使用者自己乘上去；本仓库不处理。

## 4. 时间戳

| 驱动的对时方式 | 消息时间戳 |
|---|---|
| 没有对时（默认） | 电脑收到数据包时的系统时间（`pub_handler.cpp:265`） |
| PTP / gPTP 或 GPS | 雷达数据包里的时间 |

没有对时也能跑：雷达和 IMU 的时间都来自同一个系统时钟。但时间戳里带着网络和调度的抖动，对精度有多大影响没有测过。运行期间不要让系统时钟跳变（NTP 大步校时）。

`slam` 模式实时位姿的时间戳是**发布时刻**，不是扫描时刻（上游如此，见 [modes.md](modes.md) 第 3 节）。真机上它等于扫描结束时刻加处理时间，下游按时间戳插值时要知道这一点。最终轨迹（`traj_final.tum`）的时间戳是扫描结束时刻。

## 5. 出发前先排演

不接硬件，把数据集片段改写成驱动的格式，走一遍真机的流程。每次改了代码、配置或镜像之后，上机前做一次。

```bash
# 1. 把 smoke 片段改写成驱动第 2 版的消息类型，加速度从 m/s² 换成 g
star convert ~/star_data/rtk_slam/clips/smoke.bag ~/star_data/rehearsal/smoke_driver2.bag \
    --livox v2 --imu-g-to-ms2 /livox/imu --gravity 0.101971621

# 2. 终端 A：和真机一样启动
star live slam --name slam_rehearsal --record-raw

# 3. 终端 B：另一个容器当传感器（不带 --clock，墙上时钟）
docker run --rm --network host -v ~/star_data/rehearsal:/d:ro star-slam:dev \
    rosbag play /d/smoke_driver2.bag --topics /livox/lidar /livox/imu

# 4. 播完后在终端 A 按 Ctrl-C
```

`--imu-g-to-ms2` 这个选项做的是「乘以 `--gravity`」，这里给 1/9.80665 就是反过来换成 g。

我们做的排演（2026-12-15，每项 1 次；真值是片段里的 3 个检查点，对齐 B 的 3D RMSE）：

| 运行 | 输入 | 位姿数 / 扫描数 | 对齐 B（m） | 对照：原始片段（m） |
|---|---|---|---|---|
| `lio_smoke_driver2_20261215` | 改写后的 bag，`star run lio --bag` | 1424 / 1428 | 0.050 | 0.051 |
| `slam_smoke_driver2_20261215` | 同上，`star run slam --bag` | 实时 1255，最终 1246 | 实时 0.028，最终 0.032 | 实时 0.040，最终 0.038 |
| `lio_live_rehearsal_20261215` | `star live lio` + 另一个容器播放 | 1423 / 1428 | 0.045 | 0.051 |
| `slam_live_rehearsal_20261215` | `star live slam` + 另一个容器播放 | 最终 1255 | 最终 0.032 | 最终 0.038 |

- 官方脚本交叉验证全部 OK。`--bag` 和 `live` 的运行本来没有真值，这 4 次是事后手工在 `meta.json` 里填了序列名才评测的。
- 只有 3 个检查点、每项 1 次，上表只说明「这条路径是通的，结果是正常的」，不能说明 g 单位的结果更好。
- Voxel-SLAM 的日志里 `scale_gravity: 9.8`，说明它识别出了 g（原始片段是 `1.0`）。
- `slam` 实时轨迹在 live 下没有评测：时间戳是发布时刻，而且包含初始化阶段的位姿（见第 7 节）。
- `lio_live_rehearsal` 第一次导出时程序出错（录的 bag 里没有点云话题时读错了话题），修了之后从同一份录下来的数据重新导出。数字来自重新导出。

## 6. 实验步骤

| 步骤 | 做什么 | 怎么判断 |
|---|---|---|
| 1 | 启动驱动，做第 2 节的检查 | 5 项都符合 |
| 2 | 机器人**静止**。`star live slam --name <名字> --record-raw`（或 `lio`） | 终端打印 `waiting for [...]` 之后开始每 5 秒打印一行状态 |
| 3 | 保持静止几秒，再慢慢起步 | 状态里 `rate_hz` 约 10，`age_s` < 0.2 |
| 4 | 走一条**闭合路线**，回到起点同一个位置、同一个朝向停下（地上做标记） | 途中 `max_step_m` 和速度相符（1 m/s 时约 0.1） |
| 5 | 停稳几秒后按一次 Ctrl-C | `slam`：等最后的全局优化（145 s 的片段用了 4 s，时间随路线长度增加）。再按一次 Ctrl-C 会跳过等待，这时可能没有最终轨迹 |
| 6 | 看终端最后打印的每条轨迹的统计 | 见第 7 节 |

`--record-raw` 建议每次都加：原始数据在，回来之后才能换模式、换配置重跑，也才能判断问题出在哪。

ROS master：`star live` 发现没有 master 时会自己起一个，但它退出时这个 master 也跟着退出。所以先启动驱动（它的 `roslaunch` 会带起 master），或者单独开一个 `roscore`。驱动在另一台机器上时，启动 `star live` 前设好 `ROS_MASTER_URI` 和 `ROS_IP`，它们会传进容器。

想自己写 launch 的话，`star live` 在容器里用的就是下面这个 launch（它用包装脚本 `star_slam_launch` 启动，见后面）：

```
roslaunch star_slam star_slam.launch mode:=slam config:=<配置文件>
# star 模式（FAST-LIO2 + 我们的后端）：
roslaunch star_slam star_slam.launch mode:=star config:=<FAST-LIO2 的配置> backend_config:=<后端的配置> out_dir:=<目录>
```

`star` 模式不设 `out_dir` 时不写任何文件（`finish` 只做最后的优化）；设了的话，`finish` 和 Ctrl-C 退出时写出逐帧位姿、关键帧、回环、耗时、`map.pcd` 和地图目录 `map/`（以后在上面定位用，[map_localization.md](map_localization.md)）。运行中要存地图就调 `rosservice call /star_slam/save_map`。

建图时看 `/star_slam/status` 的 `state`。变成 `failed` 就是 FAST-LIO2 的里程计失败了，`reason` 写明原因：位姿停发，后面的数据不进地图，要重新开始建图；失败前的地图还能存。没有特征的长走廊走 10 s 左右、IMU 断开超过 0.2 s 都会这样停下（[mapping_failure.md](mapping_failure.md)）。

在存好的地图里定位：launch 加 `map_dir:=<地图目录>`（离线 `star run star --map <建图的运行>`）。不给初值时搜整张地图，找到后还要再走约 5 m 才 `localized`，机器人停着不动不会定位。知道大致位置时用 `localization/init_pose` 或者 rviz 的 2D Pose Estimate（`/initialpose`）给出来：只在它 5 m 内、所有航向上搜，不用走 5 m；给错了可能定在错的地方。定位上之前不发 `/star_slam/odometry`，看 `/star_slam/status` 的 `loc_state`。`star live star` 会设成运行目录下的 `star_slam/`。

定位时下游要看 `loc_state`，只有 `localized` 时位姿可以用。传感器断流、时间戳跳变时会变成 `stale` 或 `lost`，`reason` 写明原因，各个值的意思见 [modes.md](modes.md) 的定位一节。IMU 断开超过 0.6 s 或时间戳跳变时，`restart_needed` 变成 `true`：不会自己恢复，要重启 launch，然后重新定位。

**让 systemd 或脚本来管进程时，用 `rosrun star_slam star_slam_launch` 代替 `roslaunch star_slam star_slam.launch`**，参数完全一样。节点崩溃时 `roslaunch` 会把整个 launch 停掉，但退出码仍是 0，外面分不出是崩溃还是正常停止。`star_slam_launch` 的退出码：

| 退出码 | 意思 |
|---|---|
| 0 | 从外面停的（Ctrl-C、SIGTERM），或者 `slam` 模式 `finish` 以后正常结束 |
| 1 | launch 没有启动起来（参数或配置不对） |
| 3 | 有节点自己退出；输出的最后一行写明是哪个、退出码多少 |

systemd 里写 `Restart=on-failure` 就会在崩溃后重启（这一段没有在真机和 systemd 上试过，退出码在容器里试过）。重启以后没有以前的位姿，要重新定位：不给初值时搜整张地图，再走约 5 m。

`star live`、`star run` 遇到节点自己退出时，把已有的数据导出，在 `run_info.json` 写 `node_ended`，并以非零退出。节点退出时才写的文件（例如 `star_slam/map/`）这时没有；要保住地图就在运行中调 `save_map`。

建图时里程计失败，节点不会退出（launch 的退出码不变）。`star live`、`star run` 自己收尾，导出失败前的数据，在 `run_info.json` 写 `mapping_failed`，并以非零退出。

坐标系名（默认 `world`、`imu`）和是否发布 TF 可以用这个 launch 的参数改；`star live` 没有开放这几个参数。两个上游自己还会发布 TF `camera_init → aft_mapped`（Voxel-SLAM）和 `camera_init → body`（FAST-LIO2），机器人的 TF 树里不要有同名的坐标系。

运行目录（`$STAR_DATA_ROOT/runs/<名字>/`）里会有：

| 文件 | 内容 |
|---|---|
| `traj_imu.tum` | 实时轨迹，就是 `/star_slam/odometry` 上发布过的每一个位姿 |
| `traj_final.tum` | `slam`：最后的全局优化之后的全部位姿；`star`：结束时位姿图里的全部位姿 |
| `traj_fast_lio.tum`、`star_slam/` | 只有 `star`：FAST-LIO2 自己的轨迹；后端的文件和 `star_slam/map.pcd`（按最终位姿拼的地图） |
| `map.pcd` | 地图（0.1 m 体素）。`lio` 模式要加 `--record-cloud` 才有；`star` 模式加了 `--record-cloud` 时是按 FAST-LIO2 位姿拼的 |
| `raw.bag` | 原始传感器数据（`--record-raw`） |
| `record.bag` | 接口话题的录像 |
| `run_info.json` | 位姿数、每条轨迹的统计、收尾是否成功 |
| `star_slam.log`、`resources.csv` | 日志；上游进程的 CPU 和内存 |

## 7. 没有真值时怎么判断

真机上没有全站仪检查点，`star eval` 用不了。能看的只有下面这些，它们只能发现明显的错误，**不能代替精度评测**。

| 检查 | 怎么看 | 说明 |
|---|---|---|
| 没有丢帧 | `run_info.json` 的 `odometry_received` 和雷达帧数（时长 × 10）差不多 | `slam` 模式初始化期间的帧不在最终轨迹里 |
| 没有跳变 | 每条轨迹的 `max_step_m` 和最大速度相符 | 例外见下面两条 |
| 首尾距离 | 闭合路线回到同一位置时，`end_to_start_m` 应该接近 0 | 这就是整条路线的累计漂移。`slam` 的最终轨迹在回环成立时会被修正；回环有没有成立看 `star_slam.log` |
| 地图 | 用 CloudCompare 等打开 `map.pcd`，墙面是不是单层、重访的地方有没有重影 | 定性 |
| 两种模式对照 | 用同一份 `raw.bag` 离线跑另一种模式（第 8 节），两条轨迹对齐后比较 | 相互印证，不是真值 |

`slam` 模式的两个现象，是上游的行为，不是故障：

- **初始化期间位姿会跳。** Voxel-SLAM 初始化失败会重置重来，每次重置后位姿从 `(0, 0, 30)` 重新开始（`voxelslam.cpp:1301`，z = 30 m 是上游写死的）。所以实时轨迹开头可能有 30 m 的跳变；状态里 `max_step_m` 会显示出来。stadtgarten_seq2（smoke 片段是它的开头）重置 17 次，约 17 s 后才有位姿；construction_seq2 一次都没有。
- **初始化对开头的数据很敏感，同一条路线跑两次可能不一样。** 同一个 bag，开头少收到约 50 ms 的 IMU 消息（7–10 条），stadtgarten_seq2 就从重置 17 次变成 4 次，约 5 s 就有位姿，整条轨迹的误差也跟着变（实时 0.179 → 0.157 m，最终 0.145 → 0.148 m；[results/modes.md](results/modes.md) 第 1 节）。真机上每次开机收到的第一条消息都不同，所以初始化用多久、重置几次事先说不准。反复重置的原因是起步位置的几何约束弱（周围除了地面没有多少平面），和起步时静止还是在走无关（[voxel_slam_issues.md](voxel_slam_issues.md)）。所以：**在周围有墙、柱、车这类竖直面的地方上电**，不要在空旷的草地或广场中间；等状态里 `poses` 开始连续增长、`max_step_m` 不再出现约 30 m 的跳变之后再走正式路线；十几秒后还在重置就换个地方。
- **走到约束弱的地方，中途也会重置。** 连续 10 帧以上退化就整体重置，位姿从 `(0, 0, 30)` 重新开始，并且换一个新的坐标系（新会话）；之前的轨迹只有在后来闭环时才会和新的接上。数据集上从第 16 s 起播 stadtgarten_seq2 时见过一次。
- **空旷场景里不要指望回环。** stadtgarten 的两条序列上，序列内部一条回环都没有成立（单独建图的 10 次运行），最终轨迹只经过全局 BA。
- **重置过的话，世界系原点在 z = 30 m**，不是 0。下游不要假设起点是原点。

`lio` 模式的一个现象：

- **世界系不按重力摆正。** 世界系就是开机那一刻的 IMU 系。雷达斜着装时 z 轴不是竖直方向：数据集的雷达前倾约 20°，smoke 片段走了 66 m，`lio` 的 z 变化是 −22.7 m，`slam` 是 −0.3 m。这不是漂移：对齐到检查点之后误差是 0.051 m，和平时一样。下游要用高度或水平面时必须自己处理。

## 8. 回来之后

```bash
star run slam --bag ~/star_data/runs/<名字>/raw.bag --name <名字>_slam_offline
star run lio  --bag ~/star_data/runs/<名字>/raw.bag --name <名字>_lio_offline
```

离线重跑和现场用的是同一个 launch、同一份配置。`slam` 离线时实时轨迹的时间戳会对到扫描结束时刻，并去掉初始化阶段的位姿，比现场录的那条干净。

结果要进文档时，照 AGENTS.md 写明：哪次运行、上游 commit（`meta.json` 里有）、跑了几次、没有真值。

## 9. 已知限制和待确认的问题

限制：

| 限制 | 影响 |
|---|---|
| `slam` 实时位姿的时间戳是发布时刻 | 下游做时间同步不准。要改只能给上游打补丁 |
| `slam` 在线时拿不到优化后的轨迹，只在结束时写文件 | 回环修正后的历史位姿在线不可见 |
| `lio` 世界系不按重力摆正 | 见第 7 节 |
| 里程计消息里没有速度 | 两个上游的原生输出都没有 |
| Voxel-SLAM 内存随时长增长（15 分钟的序列约 2 GB），并且一直往磁盘写逐帧点云（145 s 约 42 MB） | 长时间运行要先评估 |
| 在存好的地图里定位只有 `star` 模式有，而且没有在真机上试过 | 见第 6 节；传感器中断、进程重启时会怎样见 [localization_lifecycle_plan.md](localization_lifecycle_plan.md)。不加载地图时，每次开机都是新的世界系 |

需要你确认：

1. 实际要用的机器人、雷达和机载电脑是什么？这份说明按 Mid-360 写，别的硬件要改。
2. 要不要把 `livox_ros_driver2` 和 Livox-SDK2 加进镜像（新增两个 MIT 许可的上游，`star live` 可以顺带把驱动一起启动）？
3. `lio` 模式要不要按重力摆正世界系（在接口节点里用开头的加速度算一个固定旋转，不改上游）？
