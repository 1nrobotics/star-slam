# 两种模式和统一接口

2026-12-15。按「slam 模式用 Voxel-SLAM，lio 模式用 FAST-LIO2」的决定写。第 1–4 节是计划和核实结果，第 5 节是数据验证的结果。真机怎么做见 [real_robot.md](real_robot.md)。

## 1. 两种模式

| | `slam` | `lio` |
|---|---|---|
| 算法 | Voxel-SLAM `70fc8a28`，未修改 | FAST-LIO2 `7cc4175d`，未修改 |
| 有什么 | 里程计、滑窗 BA、回环、全局 BA；结束时给出优化后的全部位姿和地图 | 只有里程计 |
| 位姿会不会跳 | 回环成立时会跳 | 不会跳，一直漂 |
| 世界系 | 初始化成功时的 IMU 位置为原点，z 轴按估计的重力摆正 | 第一帧的 IMU 系，**不按重力摆正** |
| 启动 | 要先初始化，可能重置多次（stadtgarten_seq2 开头 17 次，约 17 s），这期间位姿不可用。原因是起步位置的几何约束弱；约束弱的地方中途也会重置并换坐标系（[voxel_slam_issues.md](voxel_slam_issues.md)） | 开机时要静止（用开头的 IMU 数据估计重力和零偏） |
| 精度（对齐 B，m） | 实时 0.050 / 0.179，最终 0.040 / 0.145 | 0.046 / 0.218 |
| 什么时候用 | 要地图、要回环、要事后的精确轨迹 | 只要连续、低延迟的里程计（例如给局部避障） |

精度是 construction_seq2 / stadtgarten_seq2，出处见 [results/voxel_slam.md](results/voxel_slam.md)。

2026-12-21 补充：第三种模式 `star` = FAST-LIO2（未修改）+ `ros/star_slam` 里我们自己写的后端（路线 R2：关键帧、回环、位姿图）。精度没有超过 FAST-LIO2（[results/star_slam.md](results/star_slam.md)），做成模式是为了能上机（[star_slam_node.md](star_slam_node.md)）。它和另外两种模式同一个 launch、同一套输出；下文的表只写 `slam` 和 `lio` 时，`star` 和 `lio` 相同，差别见第 3 节末尾。

## 2. 核实结果（读源码）

| 事项 | 结果 |
|---|---|
| FAST-LIO2 每帧输出 | `/Odometry`（`nav_msgs/Odometry`，IMU 位姿，时间戳是扫描结束时刻）、`/cloud_registered`（世界系点云）、TF `camera_init → body` |
| Voxel-SLAM 每帧输出 | 只有 TF `camera_init → aft_mapped` 和 `/map_scan`（世界系的当前扫描），**时间戳都是发布时刻**（`ros::Time::now()`，`voxelslam.cpp:28`、`voxelslam.hpp:38`），不是扫描时刻。没有里程计话题 |
| Voxel-SLAM 初始化期间 | 也在发布 TF（`voxelslam.cpp:1255`）。初始化失败重置后，坐标系从头再来 |
| Voxel-SLAM 怎么结束 | 参数 `/finish` 置真（`voxelslam.cpp:1483`），它做最后一次全局优化，写出 `alidarState.txt` |
| 两个上游订阅的雷达消息 | 都是 `livox_ros_driver/CustomMsg`（驱动第 1 版）。Mid-360 的官方驱动是 `livox_ros_driver2`，消息字段相同、包名不同 |
| IMU 加速度单位 | 两个上游都能识别单位是 g 的情况（FAST-LIO2 按静止时的模长归一；Voxel-SLAM 在话题名是 `/livox/imu` 且模长 < 2 时乘 9.8，`ekf_imu.hpp:202`） |

## 3. 统一接口

不管哪种模式，使用者只看下面这些。实现是一个小节点（可执行文件 `star_slam_interface`，源码 `ros/star_slam/src/star_slam_interface.cpp`，节点名 `star_slam`），它订阅上游的原生输出，换成统一的名字再发布；不参与估计，不改上游。

**启动**

```
roslaunch star_slam star_slam.launch mode:=slam config:=<配置文件>
roslaunch star_slam star_slam.launch mode:=lio  config:=<配置文件>
```

**输入**（话题名在配置文件里）

| 话题 | 类型 |
|---|---|
| `/livox/lidar` | `livox_ros_driver/CustomMsg`，带逐点时间 |
| `/livox/imu` | `sensor_msgs/Imu` |

**输出**

| 名字 | 类型 | 内容 |
|---|---|---|
| `/star_slam/odometry` | `nav_msgs/Odometry` | 每帧扫描一个 IMU 位姿，`world → imu`。速度不提供（全 0） |
| `/star_slam/cloud_registered` | `sensor_msgs/PointCloud2` | 当前扫描，世界系，已去畸变。有人订阅时才发布 |
| TF | | `world → imu`（坐标系名可用参数改） |
| `/star_slam/status` | `std_msgs/String`（JSON），1 Hz（墙上时钟） | `mode`、`poses` 和 `clouds`（已发布的个数）、`rate_hz`（最近 2 s 的位姿频率）、`age_s`（距上一个位姿多久）、`max_step_m`（最近 2 s 相邻位姿的最大位移） |
| `/star_slam/finish` | 服务 `std_srvs/Trigger` | `slam`：触发最后的全局优化并写出最终位姿和逐帧点云。`lio`：没有可做的，直接返回 |

**两种模式下不一样的地方**（接口没有抹平，使用者需要知道）

| | `slam` | `lio` |
|---|---|---|
| 位姿的时间戳 | **发布时刻**（扫描结束 + 处理时间）。上游不给扫描时刻，不改上游就拿不到 | 扫描结束时刻 |
| 位姿协方差 | 不提供（全 0） | FAST-LIO2 滤波器的协方差 |
| 世界系 z 轴 | 竖直向上 | 取决于启动时 IMU 的朝向 |
| 当前扫描的点云 | 降采样后的点（smoke 片段里每帧几百到几千点） | 完整的去畸变扫描（每 3 个点取 1 个） |
| 初始化期间 | 有位姿输出。初始化失败会重置，重置后位姿从 `(0, 0, 30)` 重新开始（`voxelslam.cpp:1301`），所以开头可能有 30 m 的跳变，世界系原点也可能在 z = 30 m | — |

世界系 z 轴的差别以后要抹平（让 `lio` 也按重力摆正），这次没有做。给规划器的输出（3b）已经按重力摆正。

**`star` 模式**（2026-12-21）：

```
roslaunch star_slam star_slam.launch mode:=star config:=<FAST-LIO2 的配置> backend_config:=<后端的配置> [out_dir:=<目录>]
```

| | `star` |
|---|---|
| 位姿 | 后端的修正量 × FAST-LIO2 的位姿，每帧一个。**回环成立时会跳**（和 `slam` 一样），中间不跳不漂 |
| 时间戳、协方差 | 和 `lio` 相同：扫描结束时刻；FAST-LIO2 的滤波协方差，没有按修正量旋转。在已有地图上定位时协方差是我们自己算的（3a） |
| 世界系 | FAST-LIO2 的世界系（开机时的 IMU 系，不按重力摆正），回环后按修正量变 |
| 当前扫描的点云 | FAST-LIO2 的去畸变扫描（IMU 系）按发布的位姿变到世界系 |
| 输出来自 | 后端节点 `star_slam_node` 自己（不经过 `star_slam_interface`），节点名同样是 `star_slam` |
| `/star_slam/status` 多出的字段 | `keyframes`、`queue`（等后端处理的关键帧）、`loops`（接受的回环）、`backend_ms`（最新一个关键帧的处理耗时）、`max_jump_m`（上一秒内修正量让位姿跳了多远）、`resets`（建图时总是 0）；建图时还有 `state`、`reason`、`unconstrained`（见下面） |
| `/star_slam/finish` | 处理完积压，位姿图再优化一次；设了 `out_dir` 时写出逐帧位姿、关键帧、回环、耗时和 `map.pcd`（关键帧点云按最终位姿拼接，0.1 m）。不设就什么文件都不写。设了 `out_dir` 时还写地图目录 `out_dir/map/`（[map_localization.md](map_localization.md) 第 2.1 节） |
| `/star_slam/save_map` | 服务 `std_srvs/Trigger`，只有 `star`：运行中把地图目录写到参数 `map_save_dir`（默认 `out_dir/map`），内容是此刻已进位姿图的关键帧 |
| 订阅的 IMU、雷达 | 估计地图里的重力方向，检查有没有断开（IMU 话题的参数 `imu_topic`，默认用 FAST-LIO2 配置里的 `common/imu_topic`） |
| 里程计失败 | 建图停止，不会自己恢复，见下面。时间戳倒退也算（2026-12-25 以前是后端清空重来） |
| 不跳的位姿 | 默认不提供（2026-12-21 确认只给一个位姿）。规划器要用时打开 `local_config`，见 3b（2026-12-28） |

建图时 `status` 的 `state`（变了马上发一条，不等下一次定时发送）：

| `state` | 意思 | `reason` |
|---|---|---|
| `mapping` | 正常 | 空 |
| `stale` | 0.5 s 没有新的扫描。不算失败，数据恢复就继续 | `no_lidar`、`no_imu`、`no_odometry` |
| `failed` | FAST-LIO2 的里程计失败了。位姿、点云、TF 停发，之后的扫描不进地图；**要重新开始建图**。失败前的地图还在，`finish`、`save_map` 照样能存 | `jump`、`scan_gap`、`imu_gap`、`time_jump`、`unconstrained` |

`unconstrained` 字段是最近连续多少个关键帧有方向约束不住（到 10 就失败）；这些关键帧先不进地图。每个原因的条件和门槛的依据见 [mapping_failure.md](mapping_failure.md)。

### 3a. `star` 模式在已有地图上定位（`map_dir`）

```
roslaunch star_slam star_slam.launch mode:=star config:=<FAST-LIO2 的配置> backend_config:=<后端的配置> map_dir:=<地图目录>
```

地图目录是一次 `star` 建图运行写的 `out_dir/map/`（[map_localization.md](map_localization.md)）。这时不建图，地图固定。输出和建图时不同（2026-12-22 确认）：

| 输出 | 内容 |
|---|---|
| TF `odom → imu` | FAST-LIO2 的位姿，从第一帧起，连续 |
| TF `map → odom` | 地图匹配的修正量，定位上以后才有；跟丢时保持最后的值 |
| `/star_slam/odometry`、`/star_slam/cloud_registered` | 在 `map` 系，定位上以后才发。小的修正按最多 0.1 m/s、2°/s 走完；大于 0.3 m 或 3° 的一步到位。**协方差**表示在地图里有多不确定（`map` 系的轴，ROS 的顺序）：匹配约束不住的方向会随时间变大，走廊里就是沿走廊的方向。下游应当看它，不要只看 `loc_state` |
| `/star_slam/correction_jump` | `geometry_msgs/TransformStamped`，`新_T_旧`（`map` 系）：修正一步到位时发一条，下游据此清掉旧的局部规划。第一次定位上不发 |
| `/star_slam/status` | `loc_state`（`searching` / `localized` / `stale` / `lost`，见下面）、`reason`（为什么不是 `localized`）、`restart_needed`（要重启 launch 才能恢复）、`interruptions`（中断次数）、`odometry_jumps`（其中里程计断开的次数）、`matches`（接受 / 尝试）、`searches`（找到 / 搜索）、`lost`、`misses`、`guided`（正在给定的初值附近搜索）、`confirm_left_m`（找到了一个位置，还要多少对得上的新路程才 `localized`；没有时是 `null`）、`last_match_age_s`、`dist_since_match_m`、`last_correction_m`；`pending_correction_m`（还没走完的修正）、`jumps`（一步到位的次数）、`constrained`（上次接受的匹配约束住几个方向，满分 6）、`degenerate`（没约束住 6 个的次数）、`dist_since_full_match_m`；`sigma_m`（位置最大的标准差）、`sigma_dir`（它的方向，`map` 系）、`sigma_rot_deg`、`lost_degenerate`（因为 `sigma_m` 超过 `localization/lost_sigma` = 0.5 m 而报 `lost` 的次数）。`lost` 时位姿照样发布，但只是推算 |
| 初值 | 可以不给。用参数 `localization/init_pose`，或者运行中 rviz 的 `/initialpose`（`map` 系）给。**给了**：只在它 5 m 内、所有航向上搜索，找到后再有 2 个关键帧对得上就 `localized`；附近找不到不会去搜别处，日志提示再给一个。初值要给对：给错而那里又长得像时，会定在错的地方。**没有给**：搜整张地图，找到后还要在 **5 m 的新路程**上对得上才 `localized`，停着不动、原地来回都不会定位；有两个地方分不清就一直 `searching`。规则见 [false_localization_plan.md](false_localization_plan.md)。因为退化太久而 `lost` 以后，朝向和推算差 10° 以上的地方不会被接受，机器人那时被搬走要用 `/initialpose` |
| `/star_slam/finish` | 设了 `out_dir` 时写出逐帧位姿（地图系，最终位姿图）、本次关键帧、全部配准记录；不写新地图 |
| `/star_slam/save_map` | 不可用（定位不建图） |

`loc_state` 只有 `localized` 表示「现在的位姿可以用」。状态或原因一变就马上发一条 `status`，不等下一次定时发送。

| `loc_state` | 意思 | `reason` | 下游该做什么 |
|---|---|---|---|
| `searching` | 还没有定位上 | 空 | 等；久了就给初值 |
| `localized` | 位姿可用 | 空 | — |
| `stale` | 没有新数据，或者数据刚断过，还没有和地图对上 | `no_lidar`、`no_imu`：0.5 s 没有收到雷达 / IMU 消息；`no_odometry`：有输入，但 FAST-LIO2 没有输出；`imu_gap`：IMU 断开过 0.3–0.6 s，下一帧还没有来 | 停下来等 |
| `lost` | 有数据，但不知道在哪里；正在找，除非 `restart_needed` | `imu_gap`、`time_jump`：里程计断开，断开前的位姿只拿来在附近搜；`misses`：连续 10 个关键帧对不上；`shifted`：3 次匹配都很好、修正一致，但比允许的大，说明里程计跳了；`sigma`：退化太久 | 停下来；`restart_needed` 时重启 launch，否则久了就给初值 |

- 只断雷达：恢复后有 1 个关键帧对得上就回到 `localized`；这期间推算差出约 2 m 以上时，3 个关键帧后报 `lost`，要重新定位（断 10 s 的 3 次里有 2 次）。
- IMU 断开 0.3–0.6 s：马上 `lost`。先在断开前的位姿附近搜，找到后再有 2 个关键帧对得上就 `localized`，不用再走 5 m。刚定位上不到 15 m 就断了，按没有初值处理。
- **IMU 断开超过 0.6 s，或者时间戳跳变：`lost`，不会自己恢复，要重启 launch。** `status` 里 `restart_needed` 是 `true`，日志每 10 s 报一次错，`/initialpose` 也不接受。原因是 FAST-LIO2 这时可能先和地图对得上，约半分钟后再跑飞（[localization_lifecycle_plan.md](localization_lifecycle_plan.md) 第 6 节）。自动重启是第二批的内容，还没有做。
- 按到达的时间判断，所以离线回放要接近 1 倍速。

### 3b. 给规划器的输出（`local_config`，2026-12-28）

```
roslaunch star_slam star_slam.launch mode:=star config:=… backend_config:=… local_config:=<机器人的配置>
```

只在 `star` 建图时可用，不给 `local_config` 就没有这两个话题，其它输出不变。和 `map_dir` 或别的模式一起用会直接报错退出。

| 话题 | 类型 | 内容 |
|---|---|---|
| `/star_slam/local_odometry` | `nav_msgs/Odometry` | **机体**的位姿，`local` → `base`。每帧一个（约 10 Hz），时间戳是扫描结束时刻。**没有速度，没有协方差**（全 0） |
| `/star_slam/local_cloud` | `sensor_msgs/PointCloud2` | 当前扫描（FAST-LIO2 的去畸变扫描，每 3 个点取 1 个），同一个坐标系、同一个时间戳。有人订阅才发 |

和 `/star_slam/odometry` 的区别：

- **回环时不跳**：用 FAST-LIO2 自己的位姿，不加后端的修正。代价是走远以后会慢慢漂，和地图不是同一个坐标系。
- **z 轴竖直向上**，机体从给定的位置和航向开始。重力取开头 `level_seconds` 的平均，定下来就不再改，所以前 3 s 没有输出。
- **里程计失败（`failed`）就停发**，断流（`stale`）时没有新扫描，也就没有新消息。下游只要看「多久没有收到里程计」，不用解析 `status`。star-nav 的两个规划器都是 0.5 s 收不到就停。
- 不发 TF。`status` 多一个字段 `local_output`（`true` / `false`）。

配置写机体装在哪里、从哪里开始，每台机器人一份，例子是 `configs/tudorun/local_output.yaml`：

| 参数（`star_slam/local_output/`） | 含义 |
|---|---|
| `frame`、`body_frame` | 两个坐标系的名字 |
| `level_seconds` | 平均重力用多久。太短时机器人一动就偏：TudoRun03 上 1 s 差 4.0°，3 s 差 1.1° |
| `body_in_imu` | 机体在 IMU 系里的位姿（x、y、z，米；roll、pitch、yaw，度） |
| `start` | 第一帧时机体在 `local` 系里的 x、y、z（米）和航向（度）。地面是 z = 0，所以 z 是机体离地的高度 |

怎么接 star-nav、验证结果见 [star_nav_integration.md](star_nav_integration.md)。

## 4. 离线验证走同一条路径

`star run slam|lio|star --seq <序列>`：容器里用**同一个 launch 文件**启动，录下 `/star_slam/odometry`，评测的就是这个话题上的位姿。`slam` 模式下结束时调用的也是 `/star_slam/finish` 服务。

| 命令 | 用途 |
|---|---|
| `star run slam\|lio\|star --seq <序列>` | 数据集序列，之后 `star eval` |
| `star run slam\|lio\|star --bag <文件>` | 自己录的 bag（真机数据）。没有检查点，不能 `star eval`；输出轨迹、地图、路径长度和首尾距离 |
| `star run star --bag <文件> --local-config <配置> --host-ros` | 把 bag 当成机器人，给宿主机上的规划器用（3b）：容器连宿主机的 ROS master，用 bag 的时钟。`traj_local.tum` 是 `/star_slam/local_odometry` 的位姿 |
| `star live slam\|lio\|star` | 接实时传感器：`star` 也可以加 `--local-config`。容器用宿主机网络，启动同一个 launch，录下接口话题；Ctrl-C 时收尾并导出 |

原来的 `star run voxel_slam`、`star run fast_lio` 保留：它们直接读上游的原生输出，是之前所有结果的来源，用来和新路径对数。

离线回放时 `slam` 模式用仿真时间（`rosbag play --clock`），这样「发布时刻」落在数据的时间轴上，再对到扫描结束时刻（和 `star run voxel_slam` 的做法相同）。`lio` 模式不需要，用墙上时间，和之前一样。

验收标准：两条验收序列上，新路径的结果和原路径在重复运行的波动范围内一致；交叉验证 OK。

## 5. 验证结果

全部数字和运行名在 [results/modes.md](results/modes.md)。摘要（2026-12-15，1 倍速，空闲机器，交叉验证全部 OK）：

| | `slam` 实时 / 最终（对齐 B，m） | `lio`（对齐 B，m） |
|---|---|---|
| construction_seq2，原路径基线 | 0.050–0.051 / 0.040 | 0.044–0.046 |
| construction_seq2，新路径 | 0.050 / 0.040（1 次） | 0.043、0.044、0.048（3 次） |
| stadtgarten_seq2，原路径基线 | 0.179 / 0.145 | 0.218–0.219 |
| stadtgarten_seq2，新路径 | 0.179 / 0.145（1 次） | 0.214（1 次） |

- 验收标准满足：`slam` 模式和基线逐项相同；`lio` 模式在 FAST-LIO2 自己重复运行的波动之内。
- 第一轮没有满足：新路径回放开头丢了约 50 ms 的消息，stadtgarten_seq2 的 `slam` 结果是 0.157 / 0.148 m，重置 4 次而不是 17 次。修法是 `rosbag play -d 2`（`docker/ros/run_mode.py`）。
- 由此看到 Voxel-SLAM 的初始化对开头几十毫秒的数据敏感。真机上这一点避不开，见 [real_robot.md](real_robot.md) 第 7 节。
- `star live` 和 `--bag` 只用改写成第 2 版驱动格式的 smoke 片段排演过，没有接过传感器。

## 6. 没有等确认就定下来的地方

这次是按「把代码框架搭好，做好调用接口」直接实现的，计划没有先经过确认。下面几项是自己定的，评审时请看，要改现在改代价最小：

| 项目 | 现在的做法 | 另一种做法 |
|---|---|---|
| 接口的形式 | 另起一个节点转发上游的输出，上游不改 | 给上游打补丁，直接发布统一的话题（能拿到 `slam` 的扫描时刻，但要维护补丁） |
| 话题和坐标系的名字 | `/star_slam/...`，`world → imu` | 按 star-nav 的约定来。2026-12-28 接了 star-nav：名字不改，由 star-nav 的启动文件指定话题 |
| 位姿是谁的 | IMU 的位姿 | 机器人本体的位姿（要外参）。2026-12-28 起给规划器的输出（3b）是本体的 |
| 两种模式不一样的地方 | 写在第 3 节，不抹平 | 抹平（`lio` 按重力摆正、`slam` 丢掉初始化期间的位姿） |
| 状态 | JSON 字符串 | 自定义消息类型 |
| `star live` 的网络 | 容器用宿主机网络，ROS master 由使用者指定 | 容器里自己带驱动（镜像里现在没有 Livox 驱动） |
| 旧命令 | `star run fast_lio\|voxel_slam` 保留，作为基线；`star run star_slam` 只剩 `--replay`（2026-12-21，完整运行改成 `star` 模式） | 删掉，只留模式 |
