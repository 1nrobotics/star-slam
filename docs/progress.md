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
  - 镜像里没有 Livox 驱动（livox_ros_driver2 + Livox-SDK2），真机上驱动要另外装；`lio` 模式的世界系不按重力摆正
  - 要问的：实际用什么雷达和计算机；驱动要不要放进镜像；`lio` 的世界系要不要摆正
- 「重点看 Voxel-SLAM 的问题」：`docs/voxel_slam_issues.md`（读源码 + 起播时刻实验，各 1 次）
  - 更正：之前写 stadtgarten_seq2「一开始就在走」是错的，设备前 14 s 基本静止。反复重置是因为起点处平面法向的散布过不了写死的门槛（15）；初始化成功之后连续退化也会整体重置，并换一个新会话（新原点）；stadtgarten 两条序列内部的回环候选全部卡在 ICP 的特征值门槛（9）上
  - 起播 0 / ≈0.05 / 14 / 16 / 20 s：重置 17 / 4 / 2 / 3 / 0 次，最终 0.145 / 0.148 / 0.154 / 0.148 / 0.233 m。重置次数和精度没有对应关系
  - 加了 `star run --start S`。上游和算法参数都没有改；要不要动门槛（文档第 7 节的 A–D）等决定
- 「离线存地图、在线只做定位」：`docs/map_reuse.md`。**Voxel-SLAM 没有只定位的模式**，有的是多会话建图（读入旧地图，完整再跑一遍 SLAM，在旧图里找回环，旧图的位姿也一起优化）
  - 包成 `star run slam --map <运行>`（`--map-jud`）；`star eval` 对这种运行多算对齐 M（坐标系取自地图那次运行，不对新序列拟合），`--map-exclude` 可以让某个检查点不参与地图对齐。没有等计划确认就实现了，评审时一并看
  - 四个方向都接上了。construction：开头 1–12 s，最终轨迹在地图坐标系里 0.065–0.109 m（MS0004 不参与）。stadtgarten：只在一段路上有跨会话的边（8 和 13 条），seq2 → seq1 0.129 m，seq1 → seq2 0.902 m（第 1089 s 才接上；接上之后的 13 个点 0.214 m）
  - 带地图时实时轨迹变差、每次不一样：construction_seq2 4 次 0.099–0.141 m（不带地图 0.050 m），其中 2 次是空闲机器上单独跑的；最终轨迹 0.040–0.047 m。内存 4.4–11.1 GB，旧地图位姿最大动了 1.0 m
- 全面对比：`docs/results/comparison.md`。四条序列 × `lio` / `slam` 实时 / `slam` 最终 / `slam --map`，加 RTK 自己和以前的后端
  - 新跑了 construction_seq1、stadtgarten_seq1 的 `lio` 和 `slam`。construction_seq1 按规程 0.21–0.23 m，由检查点 MS0004 一个点决定（真值时间戳比停稳早 2.7 s）；去掉它 0.05–0.06 m。规程没改，加了诊断工具 `python -m star.eval.sensitivity`
  - stadtgarten_seq1：`lio` 0.389 m（并行 1 次、空闲机器 1 次，逐项相同），`slam` 0.459 / 0.455 m
  - 今天新增的运行大多是 2–6 个容器并行跑的。两次并行的 `lio` 重复单帧最大耗时 251、228 ms，超过 100 ms，不能用
  - 两条 stadtgarten 带地图运行的实时轨迹，和官方脚本的交叉验证不一致（差 7.5、25.8 mm）：整条实时轨迹跨两个坐标系，误差几十米，官方脚本在 UTM 里比、我们在 ENU 里比，差一个投影比例（4×10⁻⁴）。阈值没改，按不一致记
- 重新 `star build`（镜像 `4299f0b9e511`，只有 `docker/ros` 一层变了）并跑了 smoke：`lio_smoke_20261215d`、`slam_smoke_20261215d` 和旧镜像上的 `…c` 数字相同，交叉验证 OK。两条验收序列没有重跑：上游 commit、配置、补丁都没有变
- 没解决 / 要问的：
  - construction_seq1 的主数字用哪种（按规程，还是不算 MS0004）
  - Voxel-SLAM 的三个门槛要不要动（`docs/voxel_slam_issues.md` 第 7 节）
  - 要不要自己做「固定地图、只定位」（新功能，要先写计划）
  - 带地图时结果为什么每次不同（推断是回环线程和里程计线程的先后，没有验证）；跳变是实时变差的原因也是推断
  - stadtgarten_seq1 上 `slam` 为什么比 `lio` 差；stadtgarten 的跨会话候选为什么只在一段路上过得了 ICP 检查，没有查

## 2026-12-16

- 「重点看反复重置的原因，用 BALM 能解决吗」：`docs/voxel_slam_issues.md` 第 8 节。没有新的运行，没有改上游、配置和补丁；用的是已有运行的日志和 bag 里的原始点云
  - 加了诊断工具 `python -m star.eval.init_diag log|scene`（只打印）。`log` 读上游自己打印的每次迭代；`scene` 是我们按上游平面判据重写的近似（平面多的地方比上游多算 40–50%，只用来比较位置）
  - stadtgarten_seq2 从 0–12 s 起播的 11 次运行共 132 次初始化尝试（同一段数据，不独立）：成功 11，收敛但最小特征值 < 15 的 50，BA 没收敛的 71（卡死 28、慢 43）。construction_seq2 和 stadtgarten_seq2 沿途的 30 次尝试里没有一次不收敛
  - 起点处 1 s 的点云：59% 在 5 m 内、34% 在 20 m 外，平面约 120 个（别的起点 324–671），一个水平方向只有 12–18；门槛 15 是绝对个数。离线把窗口加到 2 s，同一处是 250 个平面、最小特征值 41（估计，没有真跑）
  - 读源码：带重力的 BA 每次调用最多试 3 步、阻尼每次从 0.01 重来，3 步都被拒绝就原地不动；被拒绝的那一步加到重力上的增量没有撤回。是不是卡死的原因没有验证
  - BALM 解决不了：Voxel-SLAM 的初始化本身就是 BALM 式的体素平面 BA 加 IMU；BALM 用同一种平面，没有 IMU、初始化和退化检查。FAST-LIO2 + BALM 不重置是因为前端是 FAST-LIO2；BALM2 滑窗 BA 在这条序列上的结果是已有的（0.236–0.416 m 对 0.219 m）
  - 更正：之前写起点「除了地面以外的平面少」不准确，竖直面有 50–56 个，少的是 1 s 里凑够点数的体素，且朝向集中
- `pytest` 54 通过（新增 2 个）。没有重新 build 和跑 smoke：没有动 `docker/`、`ros/`、`configs/`、`patches/` 和 submodule
- 没解决 / 要问的：
  - BA 在起点为什么不收敛，只到「读源码 + 日志分类」这一步；再往下要在上游加输出（补丁）
  - 要不要做选项 E（`LocalBA/win_size` 10 → 20 的敏感性实验）、C（门槛做成参数）、F（静止初始化的后备）。都没有做
  - 昨天留下的问题没有变化

## 2026-12-17

- 「找一下这个机器人上的 MID 360 的数据，然后再来测一下」：本机上没有 Mid-360 的原始录像，按确认用公开数据集。选了 TudoRun（RESPLE 的补充数据：Unitree Go2 + Mid-360，8 条室内序列，Qualisys 动捕真值）。核实记录 `datasets/tudorun/README.md`，结果 `docs/results/tudorun.md`
  - 数据：Hugging Face 固定 revision，AGPL-3.0，只在运行时下载（`star fetch tudorun`），不进仓库；`docs/licenses.md` 加了两行。实际下载过一次 TudoRun01，转换结果和评测用的逐字节相同
  - 录像是 ROS2 bag，话题带 `/robot1` 前缀，扫描 30 Hz。加了 `star convert --rename` 和 `--livox-merge N`（N 个扫描合成 1 个），转成 10 Hz 和 30 Hz 两种 ROS1 bag。上游、配置、补丁都没有改
  - 评测：没有官方脚本。加了 `python -m star.eval.ate`（位姿加杠杆臂，真值按时间插值，SE(3) 拟合；对出场地再回来的序列另外给「出场前拟合、回来后的误差」）。对齐和统计与 evo 对过（一致到 10⁻⁶ m）。杠杆臂的符号用数据核对（拟合值和 readme 给的差 2 mm 以内）
- 结果（10 Hz，每条 1 次；TudoRun08 和 01–03 重复了 1 次）：
  - `slam`：8 条都是 1 次初始化成功、0 次重置。最终轨迹位置 RMSE 0.005–0.009 m，实时 0.008–0.030 m；04–08 走出场地 120–170 m 回来后，最终 0.007–0.011 m
  - `lio`：01–07 是 0.019–0.031 m，回场地后 0.030–0.046 m。**TudoRun08 失败**：1.042 / 1.035 m（2 次），回场地后偏约 2 m。4 次 0.5–1.1 m 的跳变各在一处 180–240 ms 的 IMU 空档之后
  - 实验（各 1 次）：在 TudoRun02 里去掉 6 段 240 ms 的 IMU，每段之后实时误差变大（`lio` 到 0.08–0.14 m，`slam` 实时到 0.14–0.21 m）然后恢复，没有复现回不来的情况
  - 重复：01–03 两种模式两次相同到 10⁻⁶ m；TudoRun08 的 `slam` 最终轨迹两次相同
  - `lio` 单帧最大耗时 6–16 ms
- 30 Hz 直接跑（每条 1 次）：`lio` 和 10 Hz 差不多（0.016–0.029 m，TudoRun08 同样失败）。`slam` 的初始化变差：只有 2 条一次成功，5 条试 2–7 次，开头就在动的 TudoRun03 试了 31 次、29 s 后才有位姿；成功之后的最终轨迹 0.005–0.009 m。04–08 上 `slam` 少了 6–7% 的扫描
- 文档：`docs/real_robot.md` 加了 TudoRun 这一类依据、`publish_freq` 不要调高、IMU 要稳定、已有录像怎么改写；`skills/sequence-eval` 加了 TudoRun 不走 `star eval` 的说明；README 加了结果和链接
- `pytest` 63 通过。没有重新 build、没有跑 smoke 和验收序列：没有动 `docker/`、`ros/`、`configs/`、`patches/` 和 submodule
- 没解决 / 要问的：
  - `lio` 在 TudoRun08 上为什么跳了之后回不来（大厅、速度到 3 m/s、冲击更大，哪个起作用没有查）
  - `slam` 在 30 Hz 下初始化失败的确切原因（推断是窗口固定 10 个扫描，30 Hz 时只有 0.33 s；没有验证）；30 Hz 下少的扫描（大概和 IMU 空档有关，上游代码没有读）
  - TudoRun03、TudoRun05 各有一个 0.13–0.15 m 的孤立误差，落在真值空档的边上，很可能是真值；没有核实，口径没有改
  - 04–07 的 10 Hz 运行和全部 30 Hz 运行只有 1 次
  - AGPL-3.0 用在数据上的范围；要发布用这些数据渲染的图或视频之前先确认
  - 这是别人的机器人的数据。我们自己要用的机器人、雷达、机载电脑还没有定（之前留下的问题没有变化）

## 2026-12-18

- 「总结下 fastlio 在目前所有跑过的数据上的结果，做一个仓库介绍和 lio 总结视频」：没有新的运行，全部是已有运行的汇总
  - `docs/results/lio_summary.md`：RTK-SLAM（4 条序列 + smoke，26 次有效运行、3 次因单帧超过 100 ms 不能用的）和 TudoRun（8 条，10 Hz、30 Hz、重复）上 FAST-LIO2 的全部数字和运行名；README 的文档表加了一行
  - 视频 `star-slam-lio-summary.mp4`（12 个画面，3 分 21 秒，字幕，无配音）：仓库介绍 + `lio` 结果。由运行输出和报告里的数字渲染，不是屏幕录像；不进仓库，在 release `media` 的附件里
  - 视频里 RTK-SLAM 的回放画面用了 4 次 `lio` 运行的地图、轨迹和检查点（注明了数据集和 CC BY 4.0）；TudoRun 只画了数字，没有渲染它的点云、轨迹或真值（AGPL-3.0 的范围没有确认）
- 更正：`docs/results/tudorun.md` 里「TudoRun08 最后 90 s 有 6 处 180–270 ms 的 IMU 空档」数错了。按 bag 的 IMU 时间戳重新数：183 s 起有 18 处超过 100 ms，其中 8 处 180–270 ms。4 次跳变各在其中一处之后这一点没有变；另外 4 处同样长的空档之后没有跳变（之前写的是 2 处）。两份报告都改了。`datasets/tudorun/README.md` 里的「6 处 190–270 ms」是对的，没有动
- `pytest` 63 通过。没有重新 build、没有跑 smoke 和验收序列：没有动 `docker/`、`ros/`、`configs/`、`patches/`、submodule 和评测逻辑
- 没解决 / 要问的：
  - 同样长的 IMU 空档，为什么 4 处跳、4 处不跳，没有查清（看到的是：跳的 4 处，空档开始时 `lio` 的那一步是 0.24–0.28 m / 0.1 s；不跳的 4 处是 0.21、0.08、0.04、0.02 m。只是对照，没有做实验）
  - 2026-12-17 留下的问题没有变化

## 2026-12-19

- 「推送，然后用 lightning-lm 运行同样的数据集对比成功率和误差，也和 voxel slam 对比重置」
  - 推送：`feature/tudorun` 到 `6a7c853`
  - lightning-lm（`89d6347`，没有许可证）：核实了能不改代码、只用 CPU 编译（Humble，`-DENABLE_3DGS=OFF`）；它自己只输出关键帧轨迹，所以临时写了一个把它当库调用的驱动取逐扫描位姿，smoke 上驱动的关键帧和上游离线程序的输出逐字节相同；同一输入跑 3 次输出相同
  - 探查运行（临时镜像和临时驱动，都在仓库外，**不是正式结果**）：smoke、4 条 RTK-SLAM、TudoRun01–08 的 10 Hz 和 30 Hz，各两种配置（上游默认的高度过滤 / 放开），每个跑一次。数字、和 FAST-LIO2 / Voxel-SLAM 已有结果的并排、和 Voxel-SLAM 重置次数的对比都在 `docs/lightning_lm_notes.md`
  - 看到的：stadtgarten_seq2 上上游对空的雷达消息崩溃（它自己的离线程序也是）；stadtgarten_seq1 上前端漂到约 4 m，这条的交叉验证是 MISMATCH（1.75–2.27 mm），阈值没有动；TudoRun 30 Hz 的 01、02 开头跑飞；TudoRun 上回环让 16 格里 15 格变差
- 仓库里只加了文档（`docs/lightning_lm_notes.md`，`docs/system.md` 和 README 各一行）。没有加代码、镜像、配置。`pytest` 63 通过。没有 `star build`、没有跑 smoke 和验收序列：没有动 `docker/`、`ros/`、`configs/`、`patches/`、submodule 和评测逻辑
- 「不集成 lightning-lm，更新文档」，之后补充「lightning_lm 还用来对比评估」：lightning-lm **不集成进系统，仍然作为对标方法用于对比评估**
  - `docs/lightning_lm_notes.md`：去掉集成计划，写明这个决定；探查数字、重置对比、成功率的表（门槛是暂定的）留下；第 7 节列出正式对比运行之前要定的 6 件事
  - `docs/system.md`、`docs/design.md`、`docs/routes.md`、README、`docs/results/star_slam.md`、`docs/results/comparison.md`：lightning-lm 一项改成「不集成进系统，只用来对比；探查做了，正式的对比运行没做」
  - `docs/licenses.md` 加一行：不放进仓库，只在对比评估时克隆固定 commit
  - 探查用的临时镜像和驱动没有进仓库，这些数字现在不能从仓库复现
- 「把 lightning-lm 对比结论简化后更新到 pr 上，然后把现在做的试验总结成一个 15 秒 teaser 宣传视频」
  - PR #7 的描述加了一节「和 lightning-lm 的对比（探查数字）」：一张 6 行的表和 4 条结论，没有新的运行
  - 视频 `star-slam-teaser.mp4`（5 个画面，15.0 s，1920×1080，无配音）：由运行输出和报告里的数字渲染，不是屏幕录像；在 release `media` 的附件里，来源说明在 README。RTK-SLAM 用了 4 次 `lio` 运行的地图和轨迹；TudoRun 和 lightning-lm 只画了数字
- 「视频加上配音」
  - `star-slam-teaser.mp4` 加了 5 句合成语音（Kokoro v1.0 的 `zm_yunjian`，Apache-2.0，sherpa-onnx 本机离线生成，不是真人录音），替换了 release `media` 里无配音的那一版；画面没有重新渲染（视频流的 md5 相同）。句子和来源说明在 README
  - 先试的 MeloTTS zh_en 用语音识别（SenseVoice）转写回来错字多，换成 Kokoro。成片转写回来和原文一致，只有开头的「star」和「回放 / 回访」（同音）两处不同。**我没有办法听，发音和语气没有人听过**
  - 第 5 句为了放进 2 s 的画面，从「都是公开数据的离线回放」缩成「公开数据，离线回放」
- 没解决 / 要问的：
  - `docs/lightning_lm_notes.md` 第 7 节的 6 件事（对比用的镜像和驱动放在哪、成功率的定义、高度过滤、空扫描、取哪条轨迹、离线对 1×），定了才能做正式的对比运行
  - stadtgarten_seq1 的漂移、30 Hz 开头跑飞、回环认错的原因都没有查
  - 2026-12-17 留下的问题没有变化

## 2026-12-21

- 「把代码库改成公开的，然后开始用 C++ 写这个可以部署的 slam 节点，然后单独开一个分支」：问了两件事，答复是 R2 后端做成可部署的节点、`mode:=star`、只给一个位姿；删掉带 mp4 的分支后公开
  - 分支 `feature/star-slam-node`（从 `feature/tudorun` 开出）。计划和核实结果：[star_slam_node.md](star_slam_node.md)
  - 第三种模式 `star`：`roslaunch star_slam star_slam.launch mode:=star config:=<FAST-LIO2> backend_config:=<后端>`，`star run star`、`star live star` 都走它。输出和另外两种模式同名同义，状态里多了关键帧、积压、回环、修正跳变和重置次数。不设 `out_dir` 不写文件；`finish` 另外写 `map.pcd`；输入时间倒退时后端重来
  - 估计逻辑没动：同一份录像回放，三条序列上最终轨迹、局部轨迹、关键帧和旧节点逐字节相同。实时位姿有 10 帧左右差 1 cm 量级，旧节点自己重复一次也一样（线程时序）
  - smoke 完整运行 0.051 m、`star live star` 排演 0.049 m，交叉验证都 OK；各跑 1 次。时间倒退的情况用 live 播两遍试过 1 次
  - `ros/star_slam/LICENSE` 放了 GPL-2.0 全文（根目录是 Apache-2.0）
  - `pytest` 66 通过（新加 3 个：`star` 模式的导出和配置）
- 没解决 / 要问的：
  - 两条验收序列没有用 `star` 模式做 1 倍速完整运行
  - 后端内存没有上限，长时间运行没有测；真机没有
  - 见 [star_slam_node.md](star_slam_node.md) 第 4 节末尾

## 2026-12-22

- 「推送开 PR，然后检查远端可以合并的 PR」，答复「1」（从下往上逐个合）：开了 #8（`feature/star-slam-node`）；#2–#8 按栈的顺序逐个把目标改成 `main` 后用 merge commit 合并，7 次都没有冲突。合并后 `main`（`d754023`）和 `feature/star-slam-node` 的内容相同。远端的功能分支没有删。这些 PR 都没有 CI 和评审
- 「做存地图和地图上的重定位；做之前设计方案，先对比 GLIM 和 lightning-lm 怎么做」
  - 读了 GLIM（`1a197c9`，MIT）、glim_ros1/ros2、glim_ext、gtsam_points 和 lightning-lm（`89d6347`，无许可证）的源码，仓库外克隆，没有编译和运行
  - 看到的：GLIM 能存整图、离线合并会话，没有在已有地图上定位的功能；lightning-lm 有定位模式（关键帧配 NDT、地图固定、5 帧滑窗位姿图），但在线初值写死为单位阵、不做搜索，初始化以后匹配一律判成功，没有自动重定位
  - 方案写在 [map_localization.md](map_localization.md)：存关键帧地图目录；定位时 FAST-LIO2 不动，后端拿关键帧配固定地图（推荐的 L1）；初值 + 附近搜索；跟丢的状态机；用对齐 M 评测
  - 确认：L1；有初值 + 附近搜索；定位模式用 `map → odom → imu`，`/star_slam/odometry` 在地图系、定位上才发；lightning-lm 不跑；认错门槛 0.5 m（map_localization.md 第 6 节）
  - M1（存地图）：`star` 模式 `finish` 时写地图目录 `out_dir/map/`（关键帧位姿和点云、位姿图的边、`map.pcd`、`map.json` 里的重力方向），新服务 `/star_slam/save_map`。估计逻辑没动：smoke 和 construction_seq2 的回放和 12-21 逐字节相同；smoke 完整运行 0.051 m、交叉验证 OK（各 1 次）。重力的整段平均和按 FAST-LIO2 做法的初值差 0.36°。`save_map` 服务运行中调用没试过；回放的运行没有 IMU，地图里没有重力
- M2–M4（在地图上定位）：`6bee3e8`。后端拿关键帧对固定的地图做 GICP，在初值附近搜索，找到后要再确认一次，跟丢后进入 `lost`；定位模式下 TF 是 `map → odom → imu`。实现说明在 [map_localization.md](map_localization.md) 第 8 节
  - 跑了 6 次定位、3 次建图，都是 1 倍速、各 1 次。结果在 [results/map_localization.md](results/map_localization.md)，交叉验证都 OK
  - 对齐 M（实时发布的位姿）：construction 0.052 m 和 0.046 m（不算 MS0004）；stadtgarten_seq2 → seq1 0.186 m；stadtgarten_seq1 → seq2 0.507 m（两条序列只部分重合，跟丢 3 次，最长一次搜索 58 s，生效时跳 0.84 m）
  - 从 300 s 开始、没有初值的那次：114 次搜索都没找到，整段不发布（没有全局重定位）。给了偏 2 m / 30° 的初值，那次定上了，0.058 m
- 第一轮结束时没解决的（下面「全部做」那一条里都处理了）：
  - **selftest「另一个地方的地图」不通过**：一个错 7.2 m 的位姿被接受了（内点率约 0.53），错误匹配能通过搜索、确认和跟踪。这一项原来时好时坏（同一个镜像 12 次失败 9 次），查明是测试自己读了已释放的点云（这一条起初写成线程时序，是错的）；改好以后 8 次都失败，结果相同。镜像构建会跑 selftest，所以现在构建不通过。接受规则怎么改等决定
  - 工作区里还有没提交的改动：`states.txt` 记录状态切换的时刻；`matches.txt` 里搜索失败的行类别改成 1。这些改动碰上上一条，构建不通过，没有提交也没有跑
  - stadtgarten_seq1 → seq2 上「认错」几次给不出准数：输出里没有状态切换的时刻
  - TudoRun（M5）、运行中调 `save_map`、`/initialpose`、`star live star --map` 都没做
- 拿另一个场地的地图定位（第一轮代码，各 1 次）：两次都从头到尾没有发布
- 「重新 review 我们的定位算法设计，和主流 SOTA 比」，然后「全部做，做完给我结论」。设计和门槛的依据在 [map_localization.md](map_localization.md) 第 10 节，结果在 [results/map_localization.md](results/map_localization.md) A 部分
  - 做了：拒绝错的地图（穿墙检查、连续确认、歧义判断）；匹配按方向决定信任多少；输出平滑；CPU 分支定界的整图搜索；和 FAST_LIO_LOCALIZATION 对比
  - selftest 全部通过，构建恢复正常；smoke 0.053 m，交叉验证 OK。8 次运行全部重跑，各 1 次
  - 没有初值从 300 s 开始：以前定不上，现在 4.1 s 定上，0.056 m。单次搜索最长 58 s → 5 s。两次错的地图仍然都不发布；离线冷启动 157 次（其中 49 次用错的地图）没有认错
  - 精度没有变好（construction 0.052 → 0.059，0.046 → 0.048；stadtgarten 0.186 → 0.186，0.507 → 0.480）
  - 重跑时发现：从走动中启动时，只用开头 20 个 IMU 样本的重力方向错 5–8°，找对了地方也被拒绝。改成平均值后全部重跑
  - FAST_LIO_LOCALIZATION（各 1 次，探查数字）：检查点精度相当；约束弱的一段它偏到约 1.1 m，我们 0.11 m；初值偏 2 m / 30° 时它定不上
- 没解决 / 要问的：
  - 退化检测在真实数据上没有触发过，只有合成走廊的验证；没有长走廊、重复楼层的数据（长走廊的数据在下面 M3DGR 那一条里补上了）
  - stadtgarten_seq1 → seq2：跟丢 4 次，其中一段 450 s 匹配不上只能推算，找回时跳 1.15 m；`localized` 时有 1 个检查点 0.62 m（地图误差还是匹配误差分不清）
  - TudoRun（M5）、运行中调 `save_map`、`/initialpose`、`star live star --map`、真机都没做
- 「推送开 PR，把结果总结放在 PR 上；去公开数据集里找长走廊这种退化场景，引入评测」
  - 开了 #9（`feature/map-localization`）
  - 选了 M3DGR 的 Corridor01、Corridor02（轮式机器人 + Mid-360，真值只有首尾相对位姿）。`star fetch m3dgr` 下载和转换，`python -m star.eval.ends` 算首尾误差，并和没有改过的官方脚本对数（对过的轨迹都一致）；还能用轮速判断轨迹从什么时候走偏。核实记录在 [datasets/m3dgr/README.md](../datasets/m3dgr/README.md)，结果在 [results/m3dgr.md](results/m3dgr.md)。配置、阈值和 `ros/` 的代码没有改，镜像没有重新构建，没有跑 smoke
  - 9 次运行（Corridor02 上 `star` 建图和定位各 2 次，其余各 1 次）：Corridor01 能过（`lio` 0.111 m，`star` 0.038 m，`slam` 1.247 m）；Corridor02 三种模式都失败，FAST-LIO2 从约 179 s 沿走廊打滑
  - 退化检测第一次在真实数据上触发（67 次），判断对，但约束不住的方向交给了正在打滑的 FAST-LIO2；位姿偏到约 69 m 才报 `lost`。建图的回环检测在走廊里接受了 2 个错的闭环
  - 犯的错：第一批运行用了重复的名字，`slam` 写进了 `star` 的目录。那个目录作废，Corridor01 重跑了
- 没解决 / 要问的：
  - Corridor02 的失败要不要处理、怎么处理（[results/m3dgr.md](results/m3dgr.md) 第 5 节）：退化太久不再算 `localized`、回环也做退化判断、接入轮速
  - Corridor01 的 bag 和官方 sha256 不一致，真值和我们从图像解的差约 1°，原因不知道
  - 为什么 Corridor01 不打滑、`slam` 在 Corridor01 上为什么没有加上闭环，都没有查；重复楼层的数据还没有

## 2026-12-23

- 「推送走廊分支，开 PR，继续改进走廊的表现」：开了 #10（目标是 `feature/map-localization`，叠在 #9 上）。结果在 [results/m3dgr.md](results/m3dgr.md) 第 5 节
  - 回环检测加了退化判断：6 个方向没有都约束住的闭环不用。construction_seq2、stadtgarten_seq2、Corridor01 的最终轨迹和改之前逐字节相同，smoke 0.051 m，交叉验证 OK。还没有在完整运行里真正拦下过一个闭环，证据是重算和合成走廊
  - 打滑的原因：转弯以后 IMU 预测的前向加速度偏了 0.2–0.3 m/s²，不是激光拉错。原来怀疑的重力初始化排除了
  - 打滑没有解决。诊断里只有 `point_filter_num: 1` 有帮助：5 个起点都不发散，首尾误差 0.4–2.2 m（默认配置多数是 60 m 或十公里级）。默认配置没有改
  - 当时撤回了「退化太久不再算 `localized`」和「轮速在 FAST-LIO2 之外融合」两条建议；前一条当天又决定要做，见下一条
- 「退化之后用协方差来表征定位状态，退化太久就先报定位丢失，轮速融合写入未来计划，轮速本身在地面摩擦差时也存在打滑」。设计在 [degeneracy_plan.md](degeneracy_plan.md) 第 2 节
  - 定位时 `/star_slam/odometry` 的协方差改成我们自己算的：匹配约束不住的方向随时间增长；位置标准差超过 0.5 m 报 `lost`
  - Corridor02 在 Corridor01 的地图里（2 次）：打滑时 185.8 / 186.8 s 报 `lost`，偏约 3 m（以前 208.3 s，约 69 m）；其中 1 次走出走廊后找回，终点 0.095 m，另 1 次 FAST-LIO2 发散，一直是 `lost`。代价：没有打滑的第一条走廊也有约 56 s 是 `lost`
  - 前两版报 `lost` 以后会在错的走廊里「找回」。现在要求找到的位姿和推算的相符（每个方向分开查），2 次都没有再认错
  - 其他定位序列重跑（各 1 次）：没有多报 `lost`，精度没有变化（[results/map_localization.md](results/map_localization.md) C 部分）。离线冷启动 157 次，0 次定错。同一份 FAST-LIO2 输出重放给新旧后端，建图的最终轨迹逐字节相同
  - selftest「另一个地方的地图」换 20 个随机种子，有 6 个会接受错的位姿（内点率 0.50–0.54），改之前的代码也一样，是原有的弱点。没有改门槛，测试里固定了种子并写明
- 决定：`point_filter_num` 先不改，保持 3。Corridor02 建图因此仍然会失败
- 没解决的：
  - 协方差的数值偏乐观：打滑时真实误差是标准差的约 5–6 倍
  - 错的地图在内点率 0.50–0.54 时可能被接受（上面 6/20）
  - 轮速融合是未来计划，做之前要确认有没有轮式里程计、能不能给 FAST-LIO2 打补丁
- 「继续改进地图定位的可靠性，重点解决错误重定位」。方案、原因和验收在 [false_localization_plan.md](false_localization_plan.md)，结果在 [results/map_localization.md](results/map_localization.md) D 部分
  - 以前说的「157 次冷启动 0 次定错」不能说明不会认错。启动加密、每次看 25 s、加上走廊以后：正确位置在地图里 256 次，认错 27 次，其中 25 次在 Corridor01
  - 加了六条规则：没有初值直接搜整张地图；被拒绝的候选也算歧义；候选 5 → 20；没有初值时走过 5 m 才 `localized`；刚定位上时 3 个关键帧匹配不上就 `lost`；搜索的内点率门槛 0.5 → 0.6
  - 给了初值时只搜附近，找不到就提示再给一个（和用户确认过）

## 2026-12-24

- 防止认错的规则：验收做完
  - 离线冷启动，正确位置在地图里：256 次认错 27 → 0，定对 218 → 223。没有用来选规则的 stadtgarten_seq1 → seq2：107 次认错 1 → 0，定对 62 → 50
  - 正确位置不在地图里：construction 133 次 28 → 0，stadtgarten_seq2 → seq1 44 次 5 → 0；Corridor01 仍有 24 / 79（以前 71）
  - 1 倍速定位 11 次：精度没有变，错的地图不发布，Corridor02 两次都没有认错。建图重放的最终轨迹逐字节相同，所以没有重跑两条验收序列的完整建图
  - 代价：没有初值时第一次定位一般晚 3–7 s；stadtgarten_seq2 → seq1 晚 17 s；stadtgarten_seq1 → seq2 前 205 s 没有实时位姿；单次搜索最长 7.5 → 22.5 s
- 没解决的：
  - 长走廊里机器人在地图外仍会认错
  - 初值给错、那里又长得像时会定在错的地方；尽头是唯一特征的光滑走廊定不上
  - 数值是在同一批数据上选的，走廊只有一条，离线每组只跑了 1 次
  - `star live star --map`、TudoRun 带地图、真机都没有做
- 可靠性工作收尾（分支 `feature/localization-followup`，结果在 [results/map_localization.md](results/map_localization.md) D4）
  - 错误地图的 20 个随机种子固化成扩展测试；评测加了旋转误差，「位置对、航向错」单独统计
  - 补上两个漏洞：确认用的 5 m 只算新走过、而且匹配上的路；确认时也要和推算的位姿相符（以前只在搜索时检查）。漏洞是用 selftest 里专门构造的场景证明的，这批离线数据看不出认错率有变化：定对 273 → 267（共 363 次），认错 0 → 0，没定上 90 → 96
  - 1 倍速定位结果没有变差；建图重放逐字节相同
  - Corridor01 在地图外仍认错 24 / 79，其中 18 次航向也错。按要求不再加规则
- 命令行改名的设计在 [cli_design.md](cli_design.md)，已确认，还没有写代码
- 定位生命周期：故障试验和方案在 [localization_lifecycle_plan.md](localization_lifecycle_plan.md)，已确认，先做第一批（不再误报），还没有写代码。机器人的最大速度暂用 1.5 m/s，等用户给
  - 机器人在动时 IMU 断 1 s 以内，最后都能重新定位上，但要认错 5–29 s；断 2 s 以上，5 次都没有恢复。停着时断 3 s 没有影响
  - 更正：重负载下测到的「断 1 s 不能恢复」不成立

## 2026-12-25

- 定位生命周期第一批（不再误报）做完，分支 `feature/no-false-localized`，见 [localization_lifecycle_plan.md](localization_lifecycle_plan.md) 第 6 节，结果在 [results/map_localization.md](results/map_localization.md) D5
  - 新状态 `stale`，`status` 写明原因；IMU 断开或时间戳跳变后马上不报 `localized`；进程意外退出时 launch 返回 3
  - 故障试验做成 `star faults`，33 个场景过 31 个，误报时间都是 0 s（改之前断 0.5–5 s 误报 5–29 s）
  - 正常的 1 倍速运行、离线冷启动没有变差，建图重放的最终结果逐字节相同
  - **更正**：「IMU 断 1 s 以内都能自己恢复」不对。8 个位置里有 2 个约半分钟后跑飞，所以不重启的上限从计划的 1 s 改成 0.6 s
- 没解决的：
  - IMU 断开超过 0.6 s 或时间戳跳变后要人重启 launch，等第二批的自动重启
  - 雷达断 10 s 的 3 个位置里，有 2 个恢复慢或到片段结束没有恢复（没有误报）
  - 故障试验都在同一个手持片段上，每个 1 次；真机没有测；机器人的最大速度还没有给，暂用 1.5 m/s
  - 从代码看，建图时 IMU 断开也会收到 FAST-LIO2 重复发布的扫描，没有测（同一天处理了，见下一条）
- 建图模式：里程计失败就报错，坏数据不进地图（分支 `feature/mapping-failure`），设计和结果在 [mapping_failure.md](mapping_failure.md)
  - `status` 有 `state`：`mapping` / `stale` / `failed` 和原因；失败后停发位姿，保留失败前的地图，要重新开始建图
  - Corridor02 两次都在打滑进地图之前停下；TudoRun08 在跑飞之前停下；故障场景 11 个全过
  - 正常序列精度没有变差；除 stadtgarten_seq1 以外都没有误停
  - **更正**：IMU 断开的门槛先照搬了定位的 0.6 s，结果断 0.5 s 时地图偏 6.18 m 也没有报错。建图没有旧地图纠正，量了以后改成 0.2 s
- 没解决的：
  - stadtgarten_seq1 会因为停着时一次无害的 0.334 s IMU 断开在 1181 s 停下（全长 1602 s）
  - 没有特征的长走廊还是建不过去，只是不再建错
  - 0.2 s 的门槛没有另外的数据验证，真机没有测
  - 定位模式的自动重启等先放下

## 2026-12-27

- [system.md](system.md) 加了第 7b 节：`star` 建图和定位的流程图、每种异常怎么处理，对照代码写的。PR #14 的说明里是同样的内容。只改文档

## 2026-12-28

- 开始接 star-nav，先只用建图模式的里程计。接口、结果和后面的方案在 [star_nav_integration.md](star_nav_integration.md)
  - 探查：用 star-nav 的仿真器生成 Lite3 走 73 m 的 IMU 和雷达数据，跑 `mode:=star`，和真值比。每种装法只跑了一次，噪声是设的
  - 水平误差最大 0.2–0.4 m；Mid-360 平装时几乎看不到地面，高度漂 1.16 m，低头 30° 时 0.37 m
  - star-nav 的 `cmu` 规划器在里程计停了以后会一直发最后的速度（读代码得到），接之前要先加保护
- `star` 建图加了给规划器的输出（[modes.md](modes.md) 3b）：`/star_slam/local_odometry`、`/star_slam/local_cloud`，机体位姿、z 轴竖直、回环时不跳、里程计失败就停发。默认不开
- star-nav 的改动开了 [star-nav #81](https://github.com/1nrobotics/star-nav/pull/81)
- 用 TudoRun 回放验证 star-nav 的规划器，目标点一直在机器人前面 3 m（开环，每种一次）
  - `cmu` 能用：几乎不停，局部路径 414 次里 1 次穿过障碍物（TudoRun04）；里程计停了以后 0.49 s 停下
  - `lite` 修了两个缺陷（天花板当障碍物、换目标点时停一下），但 TudoRun04 上真实走过的路仍有 37% 的时间被它当成堵住，没有调参
- `--bag-clock` 下 bag 放完后时钟停住，FAST-LIO2 退不出来、耗时日志丢失：退出时让时钟继续走
- 检查：pytest 93 项；smoke 的 `star`、`lio`、`slam` 交叉验证 OK。验收序列没有重跑（默认的输出和计算没有变）
- 没解决的：
  - 高度的缓慢漂移 `status` 查不出来
  - 闭环没有跑，10 Hz 里程计够不够不知道
  - `lite` 把起伏的地面当成台阶
  - rosbag 在磁盘剩余不到 1 GB 时会停止录制，长的运行之前先看剩余空间
