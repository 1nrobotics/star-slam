# 路线调研：FAST-LIO2 + BALM 怎么搭成完整系统

> 2026-12-19：lightning-lm 不集成进系统，仍然作为对标方法用于对比评估。做了探查运行（[lightning_lm_notes.md](lightning_lm_notes.md)）；下文的 `star run lightning_lm` 还没有做，做法未定。

写于 2026-12-14。状态：**R1 已做完**（封装 Voxel-SLAM，见 [system.md](system.md) 和 [results/voxel_slam.md](results/voxel_slam.md)）；**R2 做了 S0–S3**（`ros/star_slam`），结果是没有超过 FAST-LIO2，见 [results/star_slam.md](results/star_slam.md) 和第 5 节末尾；R3 没有开始。

目标（2026-12-14 确认）：做一套完整的激光定位系统，结构类似 ORB-SLAM（跟踪、局部建图、回环、全局优化、地图复用），用 FAST-LIO2 和 BALM 搭起来，在公开数据集上验证；lightning-lm 作为对标。

## 1. ORB-SLAM 的结构对应到激光上

| ORB-SLAM 的部分 | 作用 | 激光上的对应 | 港大 MARS 已有的实现 |
|---|---|---|---|
| 跟踪（Tracking） | 每帧实时出位姿 | 激光惯性里程计 | FAST-LIO2 |
| 局部建图（Local Mapping） | 对最近的关键帧做局部 BA | 滑动窗口内的激光 BA | BALM2（`bavoxel.hpp`） |
| 回环（Loop Closing） | 认出来过的地方，做位姿图优化 | 点云描述子 + 位姿图 | STD、BTC（Voxel-SLAM 内） |
| 全局 BA | 回环后或结束时整体优化 | 分层 BA | HBA |
| 地图保存、重定位、多地图 | 在已有地图里定位 | 多会话地图 | Voxel-SLAM 内有 |

## 2. 港大自己是怎么把 BALM 和里程计接起来的

我读了三处代码（BALM `5dc1bf9`、HBA `a0cdd47` 的 README、Voxel-SLAM `70fc8a2`），没有编译运行。有三种接法：

**(a) BALM 第一版的后端 `balm_only_back`**（`BALM-old/src/`）。订阅前端（LOAM）发布的里程计和点云，维护 20 帧的滑动窗口，每次边缘化 5 帧，发布精修后的位姿。前端不知道后端的存在。这是「里程计 + BALM」最直接的官方样例，但它是第一版的代码（区分角点和面点），不是 BALM2。

**(b) 离线：里程计跑完，导出点云和位姿，再做全局 BA。** BALM2 的 `benchmark_realworld` 和 HBA 都是这种。`benchmark_realworld` 只是论文实验的演示程序，放不下整条序列（见 [balm_notes.md](balm_notes.md)）；HBA 是为整条序列做的。

**(c) Voxel-SLAM：港大自己做的完整系统**，论文的说法就是照 ORB-SLAM3 的思路做的（短期、中期、长期、多地图数据关联）。五个模块：初始化、里程计、局部建图（窗口 10 帧的激光惯性 BA）、回环（BTC 描述子）、全局建图（分层 BA）。GPL-2.0，ROS1 Noetic，依赖 GTSAM 4.0.3，自带 Mid-360 配置，约 8500 行。
注意：**它的里程计不是 FAST-LIO2**，而是自己的一套（基于体素地图），为的是让里程计和 BA 共用同一张地图。

## 3. FAST-LIO2 + BALM 的核心难点

ORB-SLAM 里，跟踪用的地图点是被局部 BA 修正过的，所以 BA 的成果能反馈给跟踪，减小之后的漂移。

FAST-LIO2 做不到这一点：它的地图（ikd-tree）是按里程计位姿把点加进去的，没有「事后修正已加入的点」的接口。所以在不改 FAST-LIO2 的前提下，耦合只能是**单向**的：

- 后端能给出更准的轨迹和地图；
- 但 FAST-LIO2 自己的漂移不会因此变小，它继续对着自己那张没修正过的地图配准；
- 对外输出的位姿 = 后端估计的修正量 × FAST-LIO2 的实时位姿。回环之后修正量会跳变。

Voxel-SLAM 换掉里程计，正是为了绕开这个限制。要让 FAST-LIO2 接受反馈，就得改它的地图部分，这属于改上游算法。

## 4. 三条路线

| | 路线 | 我们写什么 | 得到什么 | 风险 |
|---|---|---|---|---|
| R1 | 直接封装 Voxel-SLAM，作为一个方法接入 | 只写封装，和接 FAST-LIO2 一样 | 港大现成的完整系统在这个数据集上的成绩 | 不是「我们的系统」；最后提交在 2025-04，Mid-360 配置是否适用这个数据集未知 |
| R2 | **自己的系统 `star_slam`**：FAST-LIO2 原样做跟踪，我们写后端，调用 BALM2 做局部 BA，再逐步加回环、全局 BA、地图复用 | 一个新的 C++ 包（后端节点） | 用 FAST-LIO2 + BALM 搭成的、结构类似 ORB-SLAM 的系统 | 单向耦合（第 3 节）；工作量大；后端的逻辑是我们自己的，要自己验证 |
| R3 | 在 R2 基础上改 FAST-LIO2，让它接受后端的修正 | 对 FAST-LIO2 的补丁 | 真正的双向耦合 | 改了上游算法，结果不再是「FAST-LIO2」；难度最大 |

**建议：R2 为主线，R1 和 lightning-lm 作为对标，R3 暂不做。** 理由：你要的是用 FAST-LIO2 和 BALM 搭的系统，那就是 R2；而 Voxel-SLAM 是同一实验室对同一问题的答案，把它跑出来，我们才知道自己的系统该达到什么水平。

## 5. R2 的分步做法

每一步都能单独评测，前一步的数字不好就不往下做。

| 步 | 内容 | 用到的上游 | 完成标志 |
|---|---|---|---|
| S0 | 离线全局 BA：对已有的 FAST-LIO2 运行结果跑 HBA | HBA | 精修前后的检查点误差对比。先回答「BA 在这个数据集上有没有用」 |
| S1 | 关键帧和子图：按距离和转角选关键帧，把相邻帧按里程计相对位姿合成子图（单帧只有约 2800 点，太稀） | 无 | 关键帧数量、子图点数的统计 |
| S2 | 局部建图：滑动窗口 BA，在线跑在 FAST-LIO2 后面，输出修正后的位姿 | BALM2 `bavoxel.hpp` | 检查点误差不比 FAST-LIO2 差；后端处理一个窗口的耗时小于窗口的时长 |
| S3 | 回环：描述子检测 + 位姿图优化 | STD（待核实许可证和接口）、GTSAM | construction_seq2 上能检出回环，误差下降 |
| S4 | 全局 BA：回环后或结束时整体优化 | HBA | 与 S0 的离线结果一致 |
| S5 | 地图保存和重定位：在一条序列建的图里，用同一场景的另一条序列定位 | | seq1 建图、seq2 定位（或反过来）的检查点误差 |

**实际结果（2026-12-14，详见 [results/star_slam.md](results/star_slam.md)）**

| 步 | 做了什么 | 结果 |
|---|---|---|
| S0 | `star refine hba` | construction_seq2 变差（0.046 → 0.058–0.081 m）；stadtgarten_seq2 对起始位姿极其敏感（0.107–0.801 m）。结论：HBA 在这里不可靠 |
| S1 | 每 10 帧一个关键帧，站着不动时并入上一个 | 344 / 452 个关键帧 |
| S2 | BALM2 的代价和 Hessian + 自己的 LM 循环；后来加了固定邻近帧和里程计先验 | **完成标志没达到**：两条序列都比 FAST-LIO2 差，默认关闭 |
| S3 | 没用 STD（许可证不明确）；改成位姿邻近 + GICP 验证 + iSAM2 位姿图 | 能检出回环（46–48 / 22–23 个）；误差没有下降（construction 持平，stadtgarten 差 1–1.6 cm） |
| S4 | `star refine hba --init traj_final.tum` | 没接进默认流程，原因同 S0 |
| S5 | 没做 | — |

按「前一步的数字不好就不往下做」，S2 没达标后本应停下；我继续做了 S3 和 S4 的命令，是为了把整条链路跑通并给出完整的对比。

数据集是否适合：我用现有轨迹查了重访情况（相隔 60 s 以上又回到 3 m 以内）。construction_seq2 有 35% 的位姿属于重访，起点和终点重合，适合测回环；stadtgarten_seq2 只有 2%，回环帮不上多少。每个场景有两条序列，可以用来测 S5。这里要更正我上次的说法：我当时说轨迹「基本不回到原处」，那是没查就说的，construction_seq2 并非如此。

## 6. 仓库结构和命名

仓库的定位从「验证框架」改为「定位系统 + 它的验证工具」。

```
ros/star_slam/            我们的系统（catkin 包，C++）           ← 新增，GPL-2.0（见下）
  src/                      后端：关键帧、局部建图、回环、全局优化
  launch/star_slam_backend.launch   一条命令启动 FAST-LIO2 + 后端（当时叫 star_slam.launch）
  config/<传感器>.yaml
star/                     命令行工具（Python，不依赖 ROS）       Apache-2.0
  methods/                  star_slam（主系统）；fast_lio、voxel_slam、lightning_lm（对标）
  datasets/ eval/ export.py report.py convert/ data/
docker/                   镜像
third_party/ patches/     上游 submodule；补丁
docs/ skills/ tests/ datasets/
```

- **命名**：我们的包、节点、启动文件都叫 `star_slam`，不沿用上游的 `benchmark_realworld` 这类名字。命令行是 `star run star_slam --seq ...`；对标方法是 `star run fast_lio | voxel_slam | lightning_lm`。
- **上游的用法变了**：之前是把上游整个程序当黑盒运行。R2 要把 BALM2 的 `bavoxel.hpp` 当库来调用。上游文件仍然不改（需要改就打补丁并写原因），FAST-LIO2 仍然原样运行。
- **许可证**：`ros/star_slam` 会和 BALM（GPL-2.0）编译在一起，所以这个包本身必须按 GPL-2.0 发布，不能是 Apache-2.0。Python 工具部分不链接上游，可以保持 Apache-2.0。这不是法律意见；仓库公开前应当确认。

## 7. 评测

沿用现有的检查点评测，所有方法和每一步都用同一套。系统输出有两种轨迹，分开报告：

- **实时轨迹**：每帧到来时系统给出的位姿（回环之前的帧不会事后变好）。这是定位系统真正交付的东西。
- **最终轨迹**：全部优化完成后的位姿。这是建图质量。

lightning-lm 和 Voxel-SLAM 也按这两种分别取数，对比才公平。

## 8. 需要确认

1. 路线：同意以 R2 为主线、R1（Voxel-SLAM）和 lightning-lm 作对标吗？
2. 接受第 3 节的单向耦合吗？也就是 FAST-LIO2 原样运行，后端只修正输出，不反馈给跟踪。
3. 许可证：`ros/star_slam` 按 GPL-2.0，可以吗？——**已确认用 GPL-2.0（2026-12-14）**
4. 先做 S0（离线 HBA，看 BA 有没有用），再做 S1 以后的在线部分，这个顺序可以吗？
5. 仓库结构按第 6 节调整。现有代码要动的地方是 `star/methods`（提炼接口）和 `configs/`（并入各方法）；我会在确认后单独提一个只调结构、不改行为的 PR，并用两条验收序列验证结果不变。
