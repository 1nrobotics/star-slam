# 存地图和在地图上重定位（`star` 模式）：对比、方案和计划

2026-12-22。状态：方案已确认（第 6 节）；**M1 已实现并验证（第 7 节）；M2–M4 已实现（`6bee3e8`，第 8 节），第一轮结果在 [results/map_localization.md](results/map_localization.md)，有一个没解决的问题（错的地图会被接受，selftest 这一项不通过）**；M5（TudoRun）、M6 的正式结果没做。分支 `feature/map-localization`（从 `main` 的 `d754023` 开出）。

目标：`star` 模式（FAST-LIO2 + 我们的后端，[star_slam_node.md](star_slam_node.md)）能

1. **存地图**：一次建图运行结束时（或运行中按需）写出一张以后能读回来的地图；
2. **在地图上定位**：下一次启动时读入这张地图，地图固定不动，输出的位姿在地图坐标系里；开机时找到自己在图里的位置（初始化），跟丢以后重新找回（重定位）。

[map_reuse.md](map_reuse.md) 里 Voxel-SLAM 的 `--map` 是多会话建图（旧图会动、接上之前在自己的坐标系里），不是这里要的「地图固定、只定位」。

## 1. 别人怎么做：读源码核实的结果

都是在仓库外克隆、只读源码，没有编译和运行。lightning-lm 没有许可证，下面只用自己的话描述做法，不复制代码。

| 仓库 | commit | 许可证 |
|---|---|---|
| koide3/glim | `1a197c9` | MIT |
| koide3/glim_ros1 / glim_ros2 | `84e203f` / `4d4ec52` | 没有 LICENSE 文件，`package.xml` 写 MIT |
| koide3/glim_ext | `2dd2193` | 没有 LICENSE 文件，`package.xml` 写 GPLv3；其中 ScanContext 模块依赖的代码是 CC BY-NC-SA 4.0（不能商用） |
| koide3/gtsam_points | `8e94654` | MIT |
| gaoxiang12/lightning-lm | `89d6347`（和 12-19 评过的是同一个，也是现在的 HEAD） | **没有**（仍然没有 LICENSE 文件） |

### 1.1 GLIM

- **没有「在已有地图上只定位」的功能**：glim、glim_ros1、glim_ros2、glim_ext 的源码里都没有（grep `relocal|localization` 只命中注释）。跟丢没有检测，也没有重定位。
- **存图**：退出时把整个因子图和子图写到一个目录。ROS1 版路径写死 `/tmp/dump`（`glim_ros1 src/glim_rosnode.cpp:57`），没有按需保存的服务。内容：能序列化的因子（IMU、相对位姿、先验）写 `graph.bin`，变量写 `values.bin`；点云配准因子不能序列化，只在 `graph.txt` 记「哪两个子图」，读回时重建（`global_mapping.cpp:546-635`）；每个子图一个目录，存位姿、逐帧位姿、float32 的点和协方差；四条 TUM 轨迹（里程计 / 优化后 × 雷达 / IMU）；当时的配置。能导出 PLY，没有 PCD。
- **读回**：只有离线查看程序会读（`GlobalMapping::load`，`global_mapping.cpp:690-905`）；在线节点启动时不读，所以不能接着建、也不能在上面定位。读入第二个会话时把它的先验因子删掉，让它「漂着」，等人工合并。
- **合并两个会话**（离线、交互）：FPFH 特征 + RANSAC（默认 4 自由度：xyz + 航向）或 GNC 做全局配准 → GICP 精配 → 一条几乎是硬约束的相对位姿因子 → 再按重叠率补子图间的配准因子（`interactive_viewer.cpp`、`manual_loop_close_modal.cpp`）。全局配准在 gtsam_points（MIT）里。
- **回环**：没有显式的回环检测，是「隐式回环」：新子图和所有 100 m 内、按当前估计重叠率 ≥ 0.1–0.2 的旧子图加配准因子（`global_mapping.cpp:430-473`）。和我们一样依赖「漂移比搜索范围小」。
- **坐标系**：`map → odom → base`，`odom → base` 是里程计位姿，`map → odom` 每次子图优化后更新。

### 1.2 lightning-lm

- **存图**：在线是 ROS2 服务 `save_map`（参数是地图名，目录已存在就整个删掉重建，`slam.cc:221-268`），离线程序跑完自动存。所有关键帧点云按优化后的位姿拼成整图，按 xy **切成 100 m 的方块**，每块一个 PCD，加 `index.txt`（原点、每块的网格坐标和文件，外加「功能点」：第一个是 `start` = 第一个关键帧的位姿），`global.pcd`，两条关键帧轨迹；可选 2D 栅格（`map.pgm` + `map.yaml`，0.2 m）。关键帧本身不单独存。块大小、块内 0.1 m 体素写死在代码里。
- **定位**：LIO 照常跑（自己的局部地图），另一个模块拿 LIO 的关键帧（约 1 m / 10°，太久没有就 2 s 强制一个）去和地图做 **NDT**（1.0 m 分辨率，最多 4 次迭代，`lidar_loc.cc:368-394`）。地图按块全部读进内存，只是把当前位置周围 ±2 块设为匹配目标。
- **融合**：两层。NDT 的结果只取 10% 的修正（往 LIO 预测方向拉回，注释说纯激光太抖，`lidar_loc.cc:543-632`）；然后进一个 5 帧的滑窗位姿图（作者自己的优化器）：地图匹配是绝对约束（0.3 m / 1°，Huber），LIO 相对位姿和 IMU 递推是相对约束。配置里的 `pgo:` 段代码不读，生效的是头文件里的默认值。输出按 IMU 频率外推，再过一个平滑器（偏差 > 5 m 直接跳），只发 TF `map → base_link`。
- **初始化**：在线初始位姿写死为单位阵（`run_loc_online.cc:33`），没有订阅 `/initialpose`。依次在「给定位姿」、`start`、上次退出时记下的位姿上各做一次 NDT，概率分 > 1.8 就算成功；**不做搜索**：航向搜索的函数写了，调用被注释掉（`lidar_loc.cc:296`）。失败了等走过 0.3 m / 10° 或 2 s 再试。
- **跟丢**：初始化成功以后，每次匹配都判为成功（`loc_success = loc_inited_ || …`，`lidar_loc.cc:852`），所以「跟丢」「靠递推」「失败」几个状态实际走不到；唯一的检查是分数连续低时打一条日志。**没有自动重定位**。
- 其他：每次匹配都把目标点云写到 `./data/tgt.pcd`；传感器系里 z < 0.5 m 的点被高度过滤丢掉（[lightning_lm_notes.md](lightning_lm_notes.md) 第 2 节）。

### 1.3 对照（加上 Voxel-SLAM 和我们现在的 `star`）

| | GLIM | lightning-lm | Voxel-SLAM（`--map`） | `star` 现在 |
|---|---|---|---|---|
| 存图 | 退出时整图因子图 + 子图 | 服务 / 离线结束时；100 m 分块 PCD + 功能点 | 每帧扫描一个 PCD + 位姿 + 回环边 | 只有 `map.pcd` 和关键帧位姿（点云不存） |
| 读回后能做什么 | 离线合并会话 | 只定位，地图固定 | 多会话建图，旧图会动 | 不能读 |
| 地图匹配 | — | NDT，按关键帧 | BTC 描述子 + ICP（回环） | — |
| 融合 | — | 只取 10% + 5 帧滑窗位姿图 | 联合位姿图 | — |
| 初始化 | 离线 FPFH + RANSAC 或手动 | 几个已知位姿上原地试，不搜索 | 描述子检索（不需要初值） | — |
| 跟丢 / 重定位 | 没有 | 实际上没有 | 回环自然接上 | — |

可以借的思路：GLIM 的「点云配准因子只存 id、读回时重建」；lightning-lm 的「LIO 照常跑、关键帧去配地图、地图固定」和「功能点 `start`」；GLIM 的 FPFH + RANSAC 做无初值的全局配准（PCL 也有，BSD）。要避开的：lightning-lm 的「初始化后永远成功」、写死的单位阵初值；ScanContext（CC BY-NC-SA）。

## 2. 方案

### 2.1 存地图（M1）

建图照常是现在的 `star` 模式。`finish` 时（和新加的服务 `/star_slam/save_map`，目录由参数 `map_save_dir` 给，默认 `out_dir/map`；`std_srvs/Trigger` 带不了参数，所以没有按调用指定目录）写一个地图目录：

```
<map>/
  map.json          版本、来源运行、star-slam commit、FAST-LIO2 commit、配置文件名、关键帧数、
                    体素、坐标系说明、地图系里的重力方向（见下）
  keyframes.txt     id t 世界系位姿（和现在 keyframes.txt 同格式，多一列点数）
  clouds/<id>.pcd   每个关键帧的点云，在它自己的 body 系，0.1 m 降采样（就是后端现有的 kf.cloud）
  graph.txt         里程计边和接受的回环边（相对位姿 + 噪声），给以后「接着建」用，定位不用
  map.pcd           整图，0.1 m（给人看、给规划器）
```

- 存关键帧而不存一张大点云：定位时按位置取附近的关键帧拼匹配目标，和回环现有的子图做法相同；整图另存一份给别的用途。
- **重力**：FAST-LIO2 的世界系是开机时的 IMU 系，没有对齐重力（[design.md](design.md) 第 3.2 节）。两次开机姿态不同，两个世界系之间就差一个任意的横滚和俯仰。地图里要记下「地图系里重力朝哪」，定位时只搜航向和平移才有意义。FAST-LIO2 把重力当作滤波状态：开头约 10 条 IMU 的平均给初值（`IMU_Processing.hpp:196`，`MAX_INI_COUNT 10`），之后在线估计，但不输出。所以节点自己估：把整次运行的每条 IMU 比力按 FAST-LIO2 的姿态（两帧之间球面插值）转到世界系后取平均——速度首尾相近时平均加速度接近 0，这个平均就是 −重力。另外按 FAST-LIO2 的做法只用前 20 条算一个初值，两者的夹角写进日志，作为核对。
- 地图目录不进 git，放在运行目录里（`$STAR_DATA_ROOT/runs/<运行>/star_slam/map/`）。

### 2.2 在地图上定位（M2）

`mode:=star map:=<地图目录>`：读入地图，进入定位。思路和现在的后端一样，只是「回环」的对象换成固定的旧地图：

- FAST-LIO2 原样跑（不改、不给它地图），后端照常每 10 帧一个关键帧。
- 每个新关键帧：取它周围最近几个**本次**关键帧拼成源点云（在 odom 系），按当前估计的 `地图 ← odom` 放到地图里；取地图里 `search_radius` 内的关键帧拼成目标；GICP 配准；用和回环相同的四道检查（内点率、内点 RMSE、相对预测的修正量）决定接不接受。
- 融合：本次的关键帧在一个 iSAM2 位姿图里，相邻关键帧之间是 FAST-LIO2 的相对位姿（现有的里程计因子），接受的地图匹配是**一元因子**（关键帧在地图系里的位姿，噪声同回环）。地图不在图里、不动。输出 = `地图 ← odom` 修正 × FAST-LIO2 位姿，和现在的输出公式相同。
- 不像 lightning-lm 只取 10%：位姿图本身就按噪声加权；一次修正跳多大在状态里报出来。
- 内存：地图关键帧全部读入（RTK-SLAM 一条序列 350–450 个关键帧，约 0.1–0.2 GB，没有分块的必要）；本次的关键帧只保留匹配要用的最近几个的点云。

### 2.3 初始化和重定位（M3、M4）

状态机：`waiting`（等初始位姿）→ `searching`（搜索）→ `localized`（定位上）→ 连续匹配失败 → `lost`（只靠 FAST-LIO2 递推）→ `searching` …，写进 `/star_slam/status`。

- **初值从哪来**，按顺序：`/initialpose`（rviz 的 2D Pose Estimate，`geometry_msgs/PoseWithCovarianceStamped`）；参数 `init_pose`；默认用地图的第一个关键帧（假定从建图的起点出发，和 lightning-lm 的 `start` 一样）。
- **搜索**（不像 lightning-lm 只在一个点上试）：初值周围 `init_radius` 内的地图关键帧作为平移候选，航向按 `init_yaw_step` 分格（初值的航向不可靠时搜一整圈），横滚、俯仰由重力定；每个候选做一次粗 GICP，取通过检查、得分最好的；**连续 2 个关键帧都配上、而且两次给出的修正一致**才进 `localized`，减少认错。
- **跟丢**：`localized` 状态下连续 `lost_after` 个关键帧没有被接受的匹配 → `lost`。`lost` 时照常输出（修正量不变，只是 FAST-LIO2 在漂），状态里报「离上次匹配走了多远」；搜索半径随这个距离变大。
- **不做（这一轮，已确认）**：没有任何初值的全局重定位（整图 FPFH + RANSAC 或描述子）。等这一轮的结果出来再定。

### 2.4 输出（定位模式）

确认结果（第 6 节）：定位模式用两级 TF，建图时三种模式不变（`world → imu`，[modes.md](modes.md) 第 3 节）。

| 输出 | 什么时候有 | 内容 |
|---|---|---|
| TF `odom → imu` | 从第一帧起一直有 | FAST-LIO2 的位姿，连续、不跳 |
| TF `map → odom` | `localized` 以后（`lost` 时保持最后的值） | 地图匹配的修正量，每次接受一个匹配会变 |
| `/star_slam/odometry` | `localized` 以后 | `map → imu`，随修正跳变；`frame_id` 是 `map` |
| `/star_slam/cloud_registered` | `localized` 以后 | 当前扫描在地图系 |
| `/star_slam/status` | 一直有 | 原有字段 + `loc_state`、`matches`（接受 / 尝试）、`last_match_age_s`、`dist_since_match_m`、`last_correction_m` |

- 坐标系名是参数 `map_frame`（默认 `map`）、`odom_frame`（默认 `odom`）、`body_frame`（默认 `imu`）。
- 定位模式不写新地图，地图目录只读。

## 3. 步骤

每步一个提交，每步都能单独检查。改了 `ros/`、`docker/`、`configs/` 的每一步都重新 `star build` 并跑 smoke，交叉验证必须 OK（建图路径不变，smoke 结果应当和 `star_smoke_20261221` 逐字节相同的那几个文件仍然相同）。

| 步 | 内容 | 检查 |
|---|---|---|
| M1 | 存地图：第 2.1 节的目录、`/star_slam/save_map` 服务、重力方向；核实重力和 FAST-LIO2 内部的是否一致 | 自检：写出再读回，位姿和点云相同；smoke 跑一次，地图目录齐全，`map.pcd` 和现在的相同 |
| M2 | 读地图 + 定位（初值 = 地图起点，不搜索），地图固定 | smoke 在自己的地图里定位：误差应当在毫米到厘米级；construction_seq2 在 seq1 的地图里 |
| M3 | 初始化：`/initialpose`、`init_pose`、半径 + 航向搜索、连续两次一致 | 从 bag 中间（例如第 60 s、300 s）开始放，不给初值和给错的初值各一次 |
| M4 | 跟丢和重定位：状态机、递推、扩大搜索 | 放一段地图以外的路（stadtgarten 两条序列只有一段重合），看 `lost` 和回到重合段后能否找回；没有接受到错误匹配 |
| M5 | 评测：`star run star --map <运行>`、`star eval` 的对齐 M 用到 `star` 模式；TudoRun 用动捕真值算地图系误差 | `pytest`；对齐 M 的结果和手算一致 |
| M6 | 正式运行和结果文档 `docs/results/map_localization.md`；和 Voxel-SLAM `--map` 的已有结果并排 | 见第 4 节 |

## 4. 怎么评测

- **口径**：沿用 `--map` 的「对齐 M」（[map_reuse.md](map_reuse.md) 第 4 节）：地图系 → ENU 的变换只用地图那次运行自己的检查点算，原样用到定位运行上，不对定位运行做任何拟合。只统计 `localized` 期间的检查点，`searching` / `lost` 期间的另列。
- **另外报**：开机到 `localized` 的时间和路程；`localized` 时间占比；最大修正跳变；**认错次数**（`localized` 时对齐 M 误差 > 0.5 m 的检查点，门槛已确认）；后端 CPU / 内存。
- **数据**：
  - RTK-SLAM：construction seq1 ↔ seq2、stadtgarten seq1 ↔ seq2，四个方向，地图用对面那条序列的 `star` 建图运行。
  - TudoRun：01–08 在同一个动捕场地；用一条（例如 01，10 Hz）建图，其余在里面定位，动捕真值，场地外大厅的那段看能否走回来后重新定位。
  - smoke：自己的地图里定位，作为每次构建后的快速检查。
- **对比**：Voxel-SLAM `--map` 用已有结果（[results/comparison.md](results/comparison.md) 第 4 节，同一口径）；lightning-lm 的定位模式不跑，只比较做法（已确认）；GLIM 没有定位功能，只在文档里比较做法，不跑。
- 每个数先跑一次，写明只跑了一次。

## 5. 不做的

- 不改 FAST-LIO2（定位时也不把地图给它）。
- 不改建图的估计逻辑和参数，不调参让定位结果好看；定位的新参数都标 `[star]` 并写理由，阈值先沿用回环的。
- 地图更新、裁剪、多张地图拼接；2D 栅格；真机。

## 6. 确认结果（2026-12-22）

1. 定位用 **L1**：FAST-LIO2 不动，后端拿关键帧配固定的地图（第 2.2 节）。
2. 初始化这一轮做到 **有初值 + 附近搜索**；无初值的全局重定位以后再定。
3. 输出改成两级 TF **`map → odom → imu`，只用在定位模式**；`/star_slam/odometry` 在地图系，**定位上以后才发**（第 2.4 节）。建图的三种模式不变。
4. lightning-lm 的定位模式**不跑**，只比较做法。
5. 认错的门槛：`localized` 时误差 **> 0.5 m**。

## 7. M1：实现和验证（2026-12-22）

实现：`ros/star_slam/include/star_slam/map_io.h`、`src/map_io.cpp`（地图目录的读写、`GravityEstimator`，不依赖 ROS）；`Backend::snapshot()`（已进位姿图的关键帧、它们之间的里程计边、接受的回环；`loop_log_` 改成在锁里追加）；节点订阅 IMU、加 `~save_map` 服务、`finish` 时写 `out_dir/map/`；自检加两项。建图的估计逻辑没有动。

镜像 `661cd10acf35`（自检全部通过）。每项跑 1 次：

| 检查 | 运行 | 结果 |
|---|---|---|
| 自检：地图目录写出再读回 | 镜像构建时 | 20 个关键帧、19 条边，位姿差 3e-14，点云逐点相同 |
| 自检：重力 | 同上 | 合成数据（倾斜 20° 的 odom 系、绕竖轴转）：两种估计都差 < 0.01° |
| 估计逻辑不变：同一份 `record.bag` 回放（3 倍速），和 12-21 的新节点比 | `ab_m1_star_slam_smoke_20261214a_20261222`、`ab_m1_star_slam_construction_seq2_20261214a_20261222` | `scan_poses.txt`、`scan_poses_local.txt`、`keyframes.txt` **逐字节相同**。construction_seq2 的地图目录：344 个关键帧、389 条边（其中 46 条回环，和 `loops.txt` 里接受的条数相同），116 MB |
| smoke 完整运行 + 评测 | `star_m1_smoke_20261222b`（`star run star --seq smoke`，1 倍速） | 四条轨迹对齐 B 都是 0.051 m，交叉验证 OK（差 0.15 mm），`launch_exit` 0。地图目录：80 个关键帧、79 条边，`map/map.pcd` 和 `star_slam/map.pcd` 相同。重力：28909 条 IMU，平均比力 9.798 m/s²，和只用前 20 条的估计差 0.36° |

（`star_m1_smoke_20261222` 是同样的运行，用的是改提示信息之前的镜像 `69a58e61aeae`，结果一样：0.051 m，OK。）

没有做 / 要注意的：

- `~save_map` 服务在运行中调用没有试过（`finish` 时写地图走的是同一个函数）。
- 只有后端回放（`--replay`）的运行没有 IMU，地图里的重力是 0 向量，日志写「gravity unknown」。M2 读到这样的地图时要报错或者退回到搜索全部姿态，到时定。
- 「和 FAST-LIO2 初值差 0.36°」比的是我们按它的做法算的初值，不是它内部最终的重力估计（它不输出）。

## 8. M2–M4：实现（2026-12-22）

M3 和 M4 在同一个提交里（`6bee3e8`）。代码在 `ros/star_slam/src/localizer.cpp`，参数在 `configs/rtk_slam/star_slam_mid360.yaml` 的 `localization:` 一节，用法见 [modes.md](modes.md) 第 3a 节。和第 2 节的方案相比有这些不同：

- 状态只有 `searching` → `localized` → `lost` 三个，没有 `waiting`：一开机就在初值附近搜索。初值默认取地图的第一个关键帧，也可以用 `~localization/init_pose` 或 `/initialpose` 给。
- 搜索的做法：候选位置是初值本身，加上半径 5 m 内的地图关键帧（间隔至少 2 m，最多 8 个）。每个位置试 18 个朝向，绕地图的重力轴转；滚转和俯仰用重力对齐。每个候选先做一次粗 GICP 排序，最好的 3 个再用精配准和检查。两个候选都通过、相差超过 1 m 或 10°、内点率相差不到 0.05 时算歧义，都不要。找到的位姿要等下一个关键帧也匹配上（修正量 ≤ 0.3 m、≤ 2°）才进入 `localized`。
- 搜索只在最新的关键帧上做，排在后面的关键帧跳过。
- `lost` 状态下照样发布位姿（只靠 FAST-LIO2 推算），搜索半径按跟丢以后走过的路变大：5 m 加上每米 0.1 m，最大 30 m。

验证（各 1 次）：selftest 有三项（初值偏 0.3 m / 3°，初值偏 4 m / 120°，另一个地方的地图）。smoke 在自己的地图里定位，79/79 次匹配接受，对齐 M 0.051 m。smoke 全程建图 0.051 m，交叉验证 OK。完整序列的结果和发现的问题见 [results/map_localization.md](results/map_localization.md)。

