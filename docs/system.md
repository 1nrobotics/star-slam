# star-slam 系统设计

2026-12-14。本文描述**现在能运行的系统**：定位算法是港大 MARS 的 Voxel-SLAM（原样封装，路线 R1），外面是本仓库的运行和验证工具。精度见 [results/voxel_slam.md](results/voxel_slam.md)，路线选择的来由见 [routes.md](routes.md)。

2026-12-15 补充：系统有两种模式，`slam`（Voxel-SLAM）和 `lio`（FAST-LIO2），用同一个 launch 文件启动，对外是同一套话题。2026-12-21 加了第三种 `star`（FAST-LIO2 + 我们的后端，第 7a 节）。本文第 2–5 节讲的是 `slam` 模式内部；两种模式的差别和统一接口见 [modes.md](modes.md)，接真实传感器见 [real_robot.md](real_robot.md)。

模块内部的描述来自我读 Voxel-SLAM `70fc8a28` 的源码（主要是 `voxelslam.cpp`），不是来自论文；拿不准的地方单独标了出来。

## 1. 目标

一套完整的激光惯性定位系统：实时给出位姿，能回环，能做全局优化，能保存地图并在已有地图里定位。目前在公开数据集上验证，不接机器人。

| 能力 | 状态 |
|---|---|
| 实时位姿 | 已验证（两条序列） |
| 回环 + 位姿图 | 已验证（construction_seq2 接受了 14 个回环） |
| 全局 BA | 已验证（两条序列的最终轨迹都比实时轨迹准） |
| 保存地图、在地图里定位 | `star` 模式：离线验证过（[results/map_localization.md](results/map_localization.md)），真机没有试过。Voxel-SLAM 自己的多会话功能见 [map_reuse.md](map_reuse.md) |
| 对标 lightning-lm | 不集成进系统，只用来对比评估（2026-12-19 决定）。做了探查运行，数字（不是正式结果）在 [lightning_lm_notes.md](lightning_lm_notes.md)；正式的对比运行没有做 |

## 2. 总览

```
 /livox/lidar (10 Hz) ─┐
 /livox/imu  (200 Hz) ─┤
                       ▼
        ┌───────────────────────────── Voxel-SLAM（一个进程，三个线程）──────────────────────────────┐
        │                                                                                            │
        │  主线程                                                                                    │
        │   初始化 ──► 里程计 ──► 局部建图（滑动窗口 BA）──┬──► 实时位姿（TF）                        │
        │      ▲         ▲              │                  │                                         │
        │      │ 退化时  │ 共用同一张   │ 滑出窗口的帧     │                                         │
        │      └─重置────┘ 体素地图     ▼                  │                                         │
        │                                                  │                                         │
        │  回环线程     关键帧 ─► BTC 描述子 ─► 候选 ─► ICP 校验 ─► 位姿图（GTSAM）──► 修正量回到主线程 │
        │                                                                                            │
        │  全局建图线程  关键帧窗口 BA；收到 finish 后做一次全局优化 ──► 最终位姿 + 逐帧点云（文件）   │
        └────────────────────────────────────────────────────────────────────────────────────────────┘
                       │
                       ▼
   star 工具：回放和录制（容器内）→ 导出两条轨迹和地图（宿主机）→ 检查点评测、RTK 对比、官方脚本交叉验证
```

和 ORB-SLAM 的对应：

| ORB-SLAM | 本系统 |
|---|---|
| 跟踪 | 里程计 |
| 局部建图 | 滑动窗口激光惯性 BA |
| 回环 | BTC 描述子 + 位姿图 |
| 全局 BA | 全局建图线程 |
| 地图集、重定位 | 多会话地图（未测） |

关键的一点：里程计和局部 BA **共用一张体素地图**，BA 改了位姿，里程计下一帧配准用的地图也跟着变；回环的修正量也会回到里程计的当前状态。这就是 FAST-LIO2 做不到、而 ORB-SLAM 式结构需要的反馈（见 routes.md 第 3 节）。

## 3. 模块

| 模块 | 做什么 | 主要参数（上游 Mid-360 原值） |
|---|---|---|
| 初始化 | 攒一个窗口的扫描，做带重力估计的激光惯性 BA。如果判定退化，或者估出的重力大小不在 9.6–10.0 m/s² 之间，就重置重来 | `LocalBA/win_size: 10` |
| 里程计 | IMU 积分做预测，点到平面残差做更新（卡尔曼滤波）；地图是自适应体素，每个体素拟合平面 | `Odometry/voxel_size: 1`，`down_size: 0.1` |
| 退化处理 | 连续多帧判定退化就整体重置，重新初始化 | `Odometry/degrade_bound: 10` |
| 局部建图 | 最近 10 帧的窗口，激光平面约束加 IMU 预积分约束一起优化；每来一帧滑出最老的一帧，连同它的位姿协方差交给回环线程 | `LocalBA/win_size: 10`，`thread_num: 5` |
| 回环 | 每 10 帧合成一个关键帧（静止不动时不建），提取 BTC 描述子，在历史关键帧里检索；得分过阈值的候选再经过 ICP 和漂移比例两道校验，通过才加回环边；位姿图用 GTSAM 的 ISAM2 | `Loop/jud_default: 0.45`，`icp_eigval: 9`，`ratio_drift: 0.01` |
| 全局建图 | 运行中按 10 个关键帧一组做 BA；收到 `finish` 后对全部关键帧做一次全局优化，结果再进位姿图 | `GBA/voxel_size: 2`，`total_max_iter: 6` |
| 多会话 | 启动时可读入以前保存的会话（`previous_map`），回环检索会跨会话进行 | 未使用 |

里程计和局部建图是怎么配合的（滤波配准 → 滑窗 BA → 位姿和地图回写），逐步的说明和源码行号见 [voxel_slam_odometry.md](voxel_slam_odometry.md)。

拿不准的：全局建图线程在运行中和结束时各做了什么，我是从变量名和调用关系读出来的（`thd_globalmapping`、`topDownProcess`、`HBA_add_edge`），没有逐行核对。

## 4. 接口

下面是 Voxel-SLAM 的原生接口。使用者不直接用它：`star_slam.launch` 里的接口节点把它换成 `/star_slam/odometry` 等统一的名字（[modes.md](modes.md) 第 3 节），`lio` 模式下也是同样的名字。

**输入**

| 话题 | 类型 | 说明 |
|---|---|---|
| `/livox/lidar` | `livox_ros_driver/CustomMsg` | 用每个点的 `offset_time` 做去畸变 |
| `/livox/imu` | `sensor_msgs/Imu` | 加速度单位自动识别（g 或 m/s²） |

外参：激光在 IMU 系下的位姿，`General/extrinsic_tran`、`extrinsic_rota`。

**输出**

| 输出 | 形式 | 说明 |
|---|---|---|
| 实时位姿 | TF `/camera_init → /aft_mapped` | IMU 位姿。**时间戳是发布时刻，不是扫描时刻**。没有里程计话题 |
| 当前扫描、局部地图、路径 | `/map_scan`、`/map_cmap`、`/map_path` 等 `PointCloud2` | 给 rviz 看的 |
| 最终位姿 | `<save_path>/<bagname>/alidarState.txt` | 每帧一行：扫描结束时刻、位置、四元数、速度、零偏、重力。只在 `is_save_map: 1` 且设置了 `finish` 后写出，且至少要有 100 帧 |
| 逐帧点云 | `<save_path>/<bagname>/<i>.pcd` | IMU 系，和最终位姿按行号对应 |
| 回环边 | `<save_path>/edge.txt` | 多会话用 |

世界系：初始化成功那一刻的 IMU 位置为原点，按估计的重力方向摆正。

**结束方式**：数据播完后执行 `rosparam set finish true`，等 `alidarState.txt` 写完再停进程。这是上游 README 的做法。

## 5. 运行流程（`star run voxel_slam`）

`star run slam` 的流程相同，区别是：容器里用 `star_slam.launch mode:=slam` 启动（脚本 `docker/ros/run_mode.py`），录的是 `/star_slam/odometry` 而不是 `/tf`，结束时调用 `/star_slam/finish` 服务。两条路径在验收序列上的结果对照见 [results/modes.md](results/modes.md)。

1. 宿主机：把配置复制到运行目录，写 `meta.json`（上游提交号、镜像 ID、配置路径）。
2. 容器内（`docker/ros/run_voxel_slam.py`）：启动 roscore 并打开仿真时间 → 加载参数 → 启动 `voxelslam` 和 `rosbag record /tf` → `rosbag play --clock` 按 1 倍速回放 → 位姿停止更新后设置 `finish` → 等最终位姿文件写完 → 停止。同时每秒采样一次进程的 CPU 和内存。
3. 宿主机（`star/export.py`）：
   - `traj_final.tum`：最终位姿。
   - `traj_imu.tum`：实时位姿。TF 的时间戳换成对应扫描的结束时刻（在两条序列上相差 ±10 ms）；初始化成功前发布的位姿丢弃。
   - `map.pcd`：逐帧点云按最终位姿拼起来，0.1 m 体素滤波。
4. `star eval`：两条轨迹各评一遍，结果在 `eval/` 和 `eval_final/`。

用仿真时间是为了让 TF 的时间戳落在数据的时间轴上，没有别的办法在不改上游的前提下拿到带时间的实时位姿。

## 6. 评测设计

- **真值**：数据集的全站仪检查点。设备在每个点上静止几秒，取静止时段内底座中心位置的均值。
- **对齐 A**：SLAM 天线轨迹和 RTK 固定解做刚体对齐。
- **对齐 B**：全部检查点做刚体对齐。
- **RTK 基线**：RTK 自己在检查点上的误差，用来回答「SLAM 和 RTK 谁准」。
- **实时和最终分开报**：实时轨迹是定位系统交付的东西，最终轨迹反映建图质量。
- **交叉验证**：原样运行数据集自带的评测脚本，它的 SE3 误差和我们同样取点方式下的结果之差必须 ≤ 1 mm。

## 7. 仓库结构

```
star/                    命令行工具（Python，宿主机，不依赖 ROS）            Apache-2.0
  cli.py                   star build / fetch / run / live / eval / report / convert
  methods/                 modes.py（slam / lio 两种模式，走统一接口）；
                           voxel_slam.py、fast_lio.py（直接读上游原生输出，基线）；star_slam.py（R2，实验性）
  export.py                运行结果 → 轨迹、地图
  eval/                    检查点评测、RTK 对齐和基线、官方脚本交叉验证、性能统计
  datasets/ convert/       数据集下载、bag 转换
docker/                  镜像：ROS Noetic + GTSAM 4.0.3 + 上游包 + ros/star_slam
  ros/                     容器内的运行脚本（run_mode.py：两种模式，bag 或实时数据）
ros/star_slam/           我们自己的 catkin 包                                GPL-2.0
  launch/star_slam.launch  mode:=slam|lio|star，启动上游节点和接口节点（star：FAST-LIO2 和后端节点）
  src/star_slam_interface.cpp   接口节点：上游原生输出 → /star_slam/*（slam、lio）
  src/star_slam_node.cpp 和其余   R2 后端（star 模式，第 7a 节）
configs/rtk_slam/        每个方法一份配置，每个参数标明来源
third_party/             上游 submodule：Voxel-SLAM、FAST_LIO、livox_ros_driver（只用消息定义）
patches/                 对上游的补丁（目前为空：两个上游都没有改）
docs/ skills/ tests/     文档、agent 用的 skill、单元测试
```

上游代码没有任何修改。许可证见 [licenses.md](licenses.md)：Voxel-SLAM 和 FAST_LIO 都是 GPL-2.0，在容器里编译成独立程序；本仓库的 Python 代码不链接它们。

## 7a. star_slam（路线 R2，`star` 模式）

`ros/star_slam` 是我们自己写的后端，接在未修改的 FAST-LIO2 后面。精度没有超过 FAST-LIO2（[results/star_slam.md](results/star_slam.md)），所以主系统仍然是 Voxel-SLAM；这一节记录它的结构。2026-12-21 起它是第三种模式 `star`，和另外两种同一个 launch、同一套输出（[modes.md](modes.md) 第 3 节，计划和核实见 [star_slam_node.md](star_slam_node.md)）。

```
/livox/lidar, /livox/imu ─▶ FAST-LIO2（未修改）─▶ /Odometry, /cloud_registered_body
                                                      │
                                    star_slam 节点 ◀──┘
                                      ├ 关键帧：10 帧扫描按 FAST-LIO2 的相对位姿合并（0.1 m 降采样）
                                      ├ 局部建图：BALM2 滑窗 BA（默认关闭）
                                      ├ 回环：位姿邻近候选 → GICP 验证
                                      └ 位姿图：GTSAM iSAM2
                                      ▼
                          /star_slam/odometry = 修正量 × FAST-LIO2 位姿；cloud_registered、status、TF
                          ~finish 服务：写出全部位姿、关键帧、回环、耗时和 map.pcd（设了 out_dir 时）
```

| 项目 | 内容 |
|---|---|
| 启动 | `roslaunch star_slam star_slam.launch mode:=star …`；离线 `star run star --seq <序列>`、实时 `star live star`，都走这个 launch。`star run star_slam --replay <run>` 只在一份录下来的 FAST-LIO2 输出上跑后端（开发用） |
| 耦合 | 单向。后端不修正 FAST-LIO2 的地图，FAST-LIO2 的漂移只能事后在位姿上补 |
| BALM2 的用法 | 只包含 `bavoxel.hpp` 和 `tools.hpp`（一个编译单元），用它的体素划分、代价和 Hessian；LM 循环是自己写的，因为上游的优化函数在平面不够时直接 `exit(0)`，并且不释放八叉树 |
| 自检 | `star_slam_selftest`（合成数据），镜像构建时运行，不过就构建失败。`star_slam_selftest extended` 是更长的定位回归测试，手动跑。`star faults` 在 smoke 片段上制造传感器断流、时间戳跳变和崩溃，检查定位状态有没有误报（[localization_lifecycle_plan.md](localization_lifecycle_plan.md)），建图有没有及时停下（[mapping_failure.md](mapping_failure.md)） |
| 许可证 | GPL-2.0（链接了 BALM） |
| 局部 BA 为什么关着 | 它用最近几十米的点、不带 IMU，重估 FAST-LIO2 已经估过的位姿，结果不好于 FAST-LIO2（[results/star_slam.md](results/star_slam.md) 第 3a 节）。Voxel-SLAM 的做法和差别见 [voxel_slam_odometry.md](voxel_slam_odometry.md) |
| 限制 | 回环靠位姿邻近找候选：漂移超过搜索半径（3 m）就找不到。能存地图、能在存好的地图里定位（[map_localization.md](map_localization.md)），但定位时不更新地图，也不能把两次建图接成一张 |

## 8. 已知限制

| 限制 | 影响 | 可能的处理 |
|---|---|---|
| 实时位姿的时间戳是发布时刻，不是扫描时刻 | 接口节点已经把 TF 转成 `/star_slam/odometry`，但时间戳只能照搬；离线时靠事后对时间戳才得到干净的实时轨迹，在线做不到 | 给上游打一个小补丁带出扫描时刻（要改上游，需要你同意） |
| 最终位姿只在结束时写文件 | 在线运行时拿不到优化后的轨迹 | 同上 |
| 不输出单帧耗时 | 性能只有 CPU 和内存 | 同上，或者从 TF 发布间隔估计 |
| 约束弱的地方反复初始化、中途重置、不闭环 | stadtgarten_seq2 开头 17 s 没有位姿；stadtgarten 两条序列都没有闭上过环。原因是三处写死或配置的「平面法向散布」门槛（15、14、9），不是起步时在运动（[voxel_slam_issues.md](voxel_slam_issues.md)） | 要不要动门槛需要你决定（该文档第 7 节）；默认不动 |
| 没有「只定位」模式 | 读入旧地图后仍是完整 SLAM，旧地图的位姿也会被优化（[map_reuse.md](map_reuse.md)） | 真要固定地图只定位，得自己写或换算法 |
| 内存约 2 GB，随时长增长 | 长时间运行要评估 | 需要更长的序列来测 |
| 上游 `package.xml` 的许可证写的是 TODO | 仓库根目录的 LICENSE 是 GPL-2.0，以它为准 | — |

## 9. 下一步

按顺序，每一步都能单独评测：

0. **真机实验**：说明写好了（[real_robot.md](real_robot.md)），只用 bag 排演过，没有接过传感器。
1. **地图复用**：做了（`star run slam --map`，[map_reuse.md](map_reuse.md)，结果在 [results/comparison.md](results/comparison.md)）。Voxel-SLAM 只有多会话建图，没有只定位。
2. **另外两条序列**：construction_seq1、stadtgarten_seq1 各跑了（[results/comparison.md](results/comparison.md)）；每个设置跑满 3 次还没做。
3. **lightning-lm 对标**：它不集成进系统，只用来对比评估（2026-12-19 决定）。探查运行做了，数字在 [lightning_lm_notes.md](lightning_lm_notes.md)，不是正式结果；正式的对比运行之前要定的事在那份文档第 7 节。
4. **stadtgarten_seq2 初始化问题**的原因：查了（[voxel_slam_issues.md](voxel_slam_issues.md)）。剩下的是要不要动门槛。
5. R2 已经做了（第 7a 节）：没有达到 Voxel-SLAM 的水平，也没有超过 FAST-LIO2。要不要继续，取决于是否接受改 FAST-LIO2（路线 R3，双向耦合），或者查清局部 BA 变差的原因。
