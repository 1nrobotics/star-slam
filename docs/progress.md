# 进度

## 2026-12-11
- 核实了 RTK-SLAM 数据集、FAST_LIO 和 BALM 上游，结果见 `datasets/rtk_slam/README.md` 和 `docs/licenses.md`
- 起草了实施计划 `docs/plan.md`
- **等待确认**：plan.md 中的待确认问题（ROS 版本、验收序列、首检查点对齐的定义、冒烟数据来源）

## 2026-12-11（确认后）
- 用户确认：Noetic；验收 construction_seq2 + stadtgarten_seq2；冒烟数据用 Range 精简下载 + CI 缓存
- 对齐 A 改为：SLAM 天线轨迹与 RTK 固定解做 SE(3) 对齐后，评估检查点误差
- 待办：CI 推到哪个 GitHub 仓库（到第 7 步时再问）

## 2026-12-11（第一阶段实现）
- 第 1 步：Docker 镜像（Noetic + FAST_LIO@7cc4175d + 只含消息定义的 livox_ros_driver v1，md5 与数据集一致）✅
- 第 2 步：`star fetch`，支持精简（Range）、全量（sha256 校验）和 clip 三种模式 ✅
- 第 3 步：`star convert`（ROS1↔ROS2、Livox v1↔v2、PointCloud2→CustomMsg、IMU g→m/s²）；PointCloud2 转出的结果与原生 CustomMsg 逐点一致 ✅
- 第 4 步：`star run`，输出 TUM 轨迹、逐帧点云 + BALM2 位姿、地图、耗时、CPU 和内存 ✅
- 第 5 步：`star eval`，包括静止检测、杆臂、对齐 A（RTK）和对齐 B（检查点 SE3），以及官方交叉验证 ✅
- 第 6 步：`star report`；两条验收序列跑通，结果见 `docs/results/phase1.md` ✅
- 第 7 步：CI 配置已写好（`.github/workflows/ci.yml`），**还没在 GitHub 上跑过**，等确定推送到哪个仓库
- 核实了几项数据问题：IMU 时间戳回退其实不存在；GT 高程是 DHHN2016（用 GCG2016 换算）；status 4 是 RTK 固定解；stadtgarten_seq2 的 IMU 比 LiDAR 早结束 58 s
- 单元测试 35 个，全部通过

## 2026-12-12
- 代码推送到 `1nrobotics/star-slam`。gh 令牌没有 `workflow` 权限，所以远端 main 不含 `.github/workflows/ci.yml`；CI 仍然**没在 GitHub 上跑过**
- 重新跑了一次 smoke 片段（run `demo_live`），结果与上次一致；做了三个视频，放在 release `media` 的附件里（不进仓库），说明见 `docs/results/phase1.md`

## 2026-12-13
- 视频移出仓库：三个视频改放 release `media` 的附件，文档用链接，`.gitignore` 排除视频文件。带视频的 PR #1 关闭，分支删除
- 新增 `AGENTS.md`（规则）和 `skills/`（第一个指南 `sequence-eval`），做法参照 star-nav
- 新增 `docs/design.md`：star-slam 作为 star-nav 定位部分的整体设计，**提案，等确认**；里面第 7 节有 6 个待定问题
- 决定保持 ROS1，不迁 ROS2。lightning-lm 对比时单独用 ROS2 镜像
- 范围确认：本仓库目标是完整的定位系统，只用公开数据集，暂不接 star-nav；顺序是 FAST-LIO2 → BALM → lightning-lm
- 写了 `docs/balm_notes.md`（**等确认**）：BALM 的示例程序把所有帧放进一个稠密窗口，两条验收序列（5870 / 8631 帧）内存放不下；它也不输出优化后的位姿。提出三种做法，推荐改用同实验室的 HBA

## 2026-12-14
- 方向调整：仓库目标是自己的定位系统 `star_slam`（FAST-LIO2 + BALM，结构类似 ORB-SLAM），lightning-lm 只作对标；主程序不沿用上游 `benchmark_*` 的命名
- 写了 `docs/system.md`（**等确认**）：调研了港大把 BALM 接到里程计上的三种方式（BALM 第一版的后端、离线 HBA、Voxel-SLAM），核心难点是 FAST-LIO2 的地图不能被后端修正，只能单向耦合；提出三条路线和分步计划
- 实测重访情况：construction_seq2 有 35% 的位姿属于重访，stadtgarten_seq2 只有 2%
- README 和 AGENTS.md 按新定位改写；GitHub 仓库描述已设置。仓库结构的调整还没做，等路线确认
- 按「先做 R1」封装了 Voxel-SLAM（`70fc8a28`，submodule，上游未改）：镜像加 GTSAM 4.0.3；`star run voxel_slam`；导出实时轨迹（来自 TF）和最终轨迹（来自 `alidarState.txt`）；`star eval` 两条轨迹都评，并新增 RTK 自身在检查点上的误差
- 两条序列各跑 2 次。对齐 B 的 3D RMSE：construction_seq2 最终 0.040 m（FAST-LIO2 0.046），stadtgarten_seq2 最终 0.145 m（FAST-LIO2 0.218）；实时轨迹 0.050–0.051 / 0.179 m。官方脚本交叉验证 10/10 通过
- 发现：stadtgarten_seq2 后段的 RTK 固定解在两个检查点上偏 0.26 m 和 1.13 m；Voxel-SLAM 在这条序列开头重置 17 次
- 文档：`docs/system.md`（系统设计，现状）、`docs/results/voxel_slam.md`（精度报告）；原来的路线调研改名为 `docs/routes.md`
- 没做：地图复用和重定位的测试、lightning-lm 对标、另外两条序列
- 「现在做 R2」：新增 `ros/star_slam`（GPL-2.0）：关键帧、BALM2 滑窗局部 BA（自己的 LM 循环）、回环（位姿邻近 + GICP）、iSAM2 位姿图；合成数据自检在镜像构建时运行。`star run star_slam`（`--replay` 只跑后端）、`star refine hba`（`--init` 选起始轨迹）。submodule 加了 BALM `5dc1bf9` 和 HBA `a0cdd47`
- 结果（`docs/results/star_slam.md`）：**后端没有超过 FAST-LIO2**。默认配置最终轨迹 construction_seq2 0.043–0.047 m（同次运行的 FAST-LIO2 0.044–0.046），stadtgarten_seq2 0.228–0.235 m（0.218–0.219）；各 2 次 1 倍速运行，交叉验证全部 OK
- 局部 BA 在回放消融里 8 种设置都没能在 stadtgarten_seq2 上不变差（0.288–0.416 m），默认关闭。原因只查清一部分：每步约 8 mm / 0.04° 的改动会累积
- HBA 不稳定：stadtgarten_seq2 上起始位姿差 1 µm 量级，结果就在 0.118 和 0.428 m 之间变；8 个组合的范围是 0.107–0.801 m。construction_seq2 上 6 个组合都比 FAST-LIO2 差
- FAST-LIO2 在机器负载高时跑出过 0.119 m（正常 0.046 m）；之后 1 倍速运行都在空闲机器上做
- 没解决：局部 BA 变差的根本原因；STD 的许可证（README 和 LICENCE 矛盾），所以回环没用描述子；地图复用（S5）没做；单向耦合这个选择还没有得到确认（GPL-2.0 已在 12-14 确认）

## 2026-12-15
- `ros/star_slam` 用 GPL-2.0，已确认；`docs/licenses.md`、`docs/routes.md` 已改
- 读了 Voxel-SLAM 里程计的源码，写成 `docs/voxel_slam_odometry.md`：每帧「迭代卡尔曼滤波配准 → 激光 + IMU 预积分滑窗 BA → 位姿和地图回写」，同一线程同步执行
- 继续查局部 BA（`docs/results/star_slam.md` 第 3a 节）。两条验收序列上各回放 12 个变体，每个 1 次：
  - 发现回放开头会漏 1–2 条消息，关键帧因此错开，同一配置两次结果差 0.005 m。已修（回放前等 2 秒），之后结果可重复。1 倍速完整运行不走这条路径，没改
  - 主因是记忆太短：36% 的窗口只有一帧固定。固定的老帧加到 40 个，stadtgarten_seq2 从 0.389 降到 0.236 m（FAST-LIO2 0.219 m），接近但没超过
  - 重力先验把倾斜和高度漂移减半，但对齐 B 基本不变
  - 体素网格平移 0.5 m，stadtgarten_seq2 的结果就在 0.343 和 0.371 m 之间变：小于约 0.03 m 的差别不算数
  - 没有一种设置明确好于 FAST-LIO2；局部 BA 保持关闭
- 为诊断加了 4 个参数（`fixed_preceding`、`gravity_sigma`、`world_grid`、`grid_offset`），默认全关；自检加了重力先验和世界系网格两项
- 没解决：construction_seq2 上固定帧越多越差（0.044 → 0.120 m；只固定窗口前面的帧时 0.097 → 0.139 m），原因没有验证；激光项权重过大只是推断，没做对照实验；1 倍速的 5 次运行里后端收到的里程计条数都和记录器一致，但两次运行之间差 1 条（5870 / 5871，8631 / 8632），是 FAST-LIO2 输出的条数不同还是两边都漏了，没有查
- 「slam 模式用 Voxel-SLAM，lio 模式用 FAST-LIO2」：计划写在 `docs/modes.md`。这次没有等确认就接着实现了（要求里写了「把代码框架搭好」），自己定的地方列在该文档第 6 节，等评审
- 统一入口 `roslaunch star_slam star_slam.launch mode:=slam|lio`，接口节点 `star_slam`（C++）：`/star_slam/odometry`、`/star_slam/cloud_registered`、TF、`/star_slam/status`、服务 `/star_slam/finish`。上游未改
- 命令：`star run slam|lio --seq <序列> | --bag <文件>`，`star live slam|lio`（接正在发布数据的 ROS master，可同时录原始数据）。原来的 `star run fast_lio|voxel_slam|star_slam` 保留作基线
- 验证（`docs/results/modes.md`）：
  - 第一轮没有复现基线：stadtgarten_seq2 的 `slam` 结果是实时 0.157 / 最终 0.148 m、重置 4 次（基线 0.179 / 0.145 m、17 次），跑 2 次相同
  - 原因是回放开头丢消息：bag 不在页缓存里时，`rosbag play` 默认等 0.2 s 不够，Voxel-SLAM 收到的第一条 IMU 晚 34–50 ms（探测 5 次里 4 次）。`run_mode.py` 加 `-d 2` 后 5 次都不丢
  - 修后各跑 1 次：`slam` 在 smoke 和两条验收序列上和基线逐项相同（0.050 / 0.040 m，0.179 / 0.145 m）。`lio`：construction_seq2 3 次 0.048、0.044、0.043 m（基线 0.044–0.046），stadtgarten_seq2 0.214 m（基线 0.218–0.219）。交叉验证全部 OK
  - 修了一个导出错误：录像里没有某个话题时，rosbags 会读出所有话题
- 发现：Voxel-SLAM 的初始化对开头几十毫秒的数据敏感，50 ms 的差别改变重置次数（17 → 4）和整条轨迹的误差；昨天 construction_seq2 两次基线之间的小差别（0.050 / 0.051 m）也是这个来源
- 真机说明 `docs/real_robot.md`：驱动设置和检查、配置、时间戳、操作步骤、没有真值时怎么检查、限制。用改写成 livox_ros_driver2 格式的 smoke 片段排演了离线和实时两种方式（各 1 次，修回放之前）。**没有在任何真机上跑过**；驱动的信息来自读它的源码，没有在硬件上核对
- 没解决：
  - 为什么 0.2 s 不够、为什么只丢 IMU 开头几条，没有查 `rosbag play` 内部；原路径的三个运行脚本没有加 `-d 2`，基线没有重跑
  - `lio_construction_seq2_20261215c` 的 0.048 m 为什么比同设置另外两次高，没有查；`lio` 在 stadtgarten_seq2 上比基线低 0.004–0.005 m，原因没有查
  - 什么条件下 Voxel-SLAM 会反复重置，没有查清
  - 镜像里没有 Livox 驱动（livox_ros_driver2 + Livox-SDK2），真机上驱动要另外装；`lio` 模式的世界系不按重力摆正
  - 要问的：实际用什么雷达和计算机；驱动要不要放进镜像；`lio` 的世界系要不要摆正
