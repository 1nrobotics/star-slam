# 两种模式和统一接口

2026-12-15。按「slam 模式用 Voxel-SLAM，lio 模式用 FAST-LIO2」的决定写。第 1–4 节是计划和核实结果，第 5 节是数据验证的结果。真机怎么做见 [real_robot.md](real_robot.md)。

## 1. 两种模式

| | `slam` | `lio` |
|---|---|---|
| 算法 | Voxel-SLAM `70fc8a28`，未修改 | FAST-LIO2 `7cc4175d`，未修改 |
| 有什么 | 里程计、滑窗 BA、回环、全局 BA；结束时给出优化后的全部位姿和地图 | 只有里程计 |
| 位姿会不会跳 | 回环成立时会跳 | 不会跳，一直漂 |
| 世界系 | 初始化成功时的 IMU 位置为原点，z 轴按估计的重力摆正 | 第一帧的 IMU 系，**不按重力摆正** |
| 启动 | 要先初始化，可能重置几次（stadtgarten_seq2 开头 17 次），这期间位姿不可用 | 静止约 0.1 s 后即可 |
| 精度（对齐 B，m） | 实时 0.050 / 0.179，最终 0.040 / 0.145 | 0.046 / 0.218 |
| 什么时候用 | 要地图、要回环、要事后的精确轨迹 | 只要连续、低延迟的里程计（例如给局部避障） |

精度是 construction_seq2 / stadtgarten_seq2，出处见 [results/voxel_slam.md](results/voxel_slam.md)。

`ros/star_slam` 里自己写的后端（路线 R2）没有超过 FAST-LIO2，不属于这两种模式。它保留为实验代码，入口是 `star run star_slam` 和 `launch/star_slam_backend.launch`。

## 2. 核实结果（读源码）

| 事项 | 结果 |
|---|---|
| FAST-LIO2 每帧输出 | `/Odometry`（`nav_msgs/Odometry`，IMU 位姿，时间戳是扫描结束时刻）、`/cloud_registered`（世界系点云）、TF `camera_init → body` |
| Voxel-SLAM 每帧输出 | 只有 TF `camera_init → aft_mapped` 和 `/map_scan`（世界系的当前扫描），**时间戳都是发布时刻**（`ros::Time::now()`，`voxelslam.cpp:28`、`voxelslam.hpp:38`），不是扫描时刻。没有里程计话题 |
| Voxel-SLAM 初始化期间 | 也在发布 TF（`voxelslam.cpp:1255`）。初始化失败重置后，坐标系从头再来 |
| Voxel-SLAM 怎么结束 | 参数 `/finish` 置真（`voxelslam.cpp:1483`），它做最后一次全局优化，写出 `alidarState.txt` |
| 两个上游订阅的雷达消息 | 都是 `livox_ros_driver/CustomMsg`（驱动第 1 版）。Mid-360 的官方驱动是 `livox_ros_driver2`，消息字段相同、包名不同 |
| IMU 加速度单位 | 两个上游都能识别单位是 g 的情况（FAST-LIO2 按静止时的模长归一；Voxel-SLAM 在话题名是 `/livox/imu` 且模长 < 2 时乘 9.8，`ekf_imu.hpp:190`） |

## 3. 统一接口

不管哪种模式，使用者只看下面这些。实现是一个小节点 `star_slam_interface`（`ros/star_slam/scripts/`），它订阅上游的原生输出，换成统一的名字再发布；不参与估计，不改上游。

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
| `/star_slam/cloud_registered` | `sensor_msgs/PointCloud2` | 当前扫描，世界系，已去畸变 |
| TF | | `world → imu`（坐标系名可用参数改） |
| `/star_slam/status` | `std_msgs/String`（JSON），1 Hz | 模式、已发布的位姿数、最近 2 s 的频率、距上一个位姿多久、最近 2 s 相邻位姿的最大位移 |
| `/star_slam/finish` | 服务 `std_srvs/Trigger` | `slam`：触发最后的全局优化并写出最终位姿和逐帧点云。`lio`：没有可做的，直接返回 |

**两种模式下不一样的地方**（接口没有抹平，使用者需要知道）

| | `slam` | `lio` |
|---|---|---|
| 位姿的时间戳 | **发布时刻**（扫描结束 + 处理时间）。上游不给扫描时刻，不改上游就拿不到 | 扫描结束时刻 |
| 位姿协方差 | 不提供（全 0） | FAST-LIO2 滤波器的协方差 |
| 世界系 z 轴 | 竖直向上 | 取决于启动时 IMU 的朝向 |
| 初始化期间 | 有位姿输出，但重置时会跳回原点 | — |

世界系 z 轴的差别以后要抹平（让 `lio` 也按重力摆正），这次没有做。

## 4. 离线验证走同一条路径

`star run slam|lio --seq <序列>`：容器里用**同一个 launch 文件**启动，录下 `/star_slam/odometry`，评测的就是这个话题上的位姿。`slam` 模式下结束时调用的也是 `/star_slam/finish` 服务。

| 命令 | 用途 |
|---|---|
| `star run slam\|lio --seq <序列>` | 数据集序列，之后 `star eval` |
| `star run slam\|lio --bag <文件>` | 自己录的 bag（真机数据）。没有检查点，不能 `star eval`；输出轨迹、地图、路径长度和首尾距离 |
| `star live slam\|lio` | 接实时传感器：容器用宿主机网络，启动同一个 launch，录下接口话题；Ctrl-C 时收尾并导出 |

原来的 `star run voxel_slam`、`star run fast_lio` 保留：它们直接读上游的原生输出，是之前所有结果的来源，用来和新路径对数。

离线回放时 `slam` 模式用仿真时间（`rosbag play --clock`），这样「发布时刻」落在数据的时间轴上，再对到扫描结束时刻（和 `star run voxel_slam` 的做法相同）。`lio` 模式不需要，用墙上时间，和之前一样。

验收标准：两条验收序列上，新路径的结果和原路径在重复运行的波动范围内一致；交叉验证 OK。

## 5. 验证结果

（实现后填写。）
