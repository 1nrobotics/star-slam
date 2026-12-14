# 精度报告：Voxel-SLAM 和 FAST-LIO2 对比 RTK（RTK-SLAM 数据集，2026-12-14）

## 结论

- **全部优化完成后，Voxel-SLAM 在两条序列上都比 FAST-LIO2 准。** 用全部检查点对齐（对齐 B）的 3D 均方根误差：construction_seq2 从 0.046 m 降到 0.040 m，stadtgarten_seq2 从 0.218 m 降到 0.145 m。
- **实时输出的位姿没有一致的优势。** construction_seq2 上 Voxel-SLAM 0.050–0.051 m，FAST-LIO2 0.046 m；stadtgarten_seq2 上 Voxel-SLAM 0.179 m，FAST-LIO2 0.218 m。
- **RTK 有固定解且天空开阔时，RTK 比两种 SLAM 都准**：这类检查点上 RTK 自身误差 1.5–5 cm。但它覆盖很少：固定解只占 construction_seq2 时长的 23%、stadtgarten_seq2 的 35%，35 个检查点里只有 9 个能用 RTK 定出来。
- **stadtgarten_seq2 后段的 RTK「固定解」是错的**：两个检查点上偏了 0.26 m 和 1.13 m，比 SLAM 差。所以这条序列上「对齐到 RTK」的结果（对齐 A）不能当作 SLAM 精度看。
- Voxel-SLAM 的代价：内存峰值约 2 GB（FAST-LIO2 约 0.25 GB）；stadtgarten_seq2 开头 17 s 初始化不成功，这段没有位姿。

## 设置

| 项目 | 内容 |
|---|---|
| 数据 | RTK-SLAM 数据集的 construction_seq2（599 s，室内外）和 stadtgarten_seq2（875 s，公园），Livox Mid-360 + 内置 IMU |
| Voxel-SLAM | `70fc8a28`，配置 `configs/rtk_slam/voxel_slam_mid360.yaml`：算法参数全部是上游 `mid360.yaml` 的原值，没有调参；外参用数据集的标定值；打开了 `is_save_map`（不开就没有文件输出） |
| FAST-LIO2 | `7cc4175d`，2026-12-11 的验收运行，没有重跑 |
| 运行 | 容器内 1 倍速回放；机器 20 核 / 30 GB |
| 真值 | 数据集的全站仪检查点（construction 16 个，stadtgarten 19 个）；RTK 是数据集自带的解算结果 |

Voxel-SLAM 每条序列跑了两次。第二次是和另一个运行同时跑的（机器负载约 2 核）。

**两种轨迹**

- **实时**：每帧扫描到来时系统给出的位姿。回环之前的位姿不会事后变好。
- **最终**：回放结束后触发全局优化（上游的做法：`rosparam set finish true`），再写出的全部位姿。FAST-LIO2 没有后端，只有实时轨迹。

**两种对齐**

- **A**：SLAM 轨迹换算到天线位置，和 RTK 固定解做刚体对齐，再看检查点误差。它回答「只靠 RTK 把 SLAM 放进大地坐标系，检查点处差多少」。
- **B**：直接用全部检查点做刚体对齐。它回答「SLAM 轨迹自身的形状有多准」。

## 结果

3D 均方根误差，单位 m。检查点全部匹配上（16/16、19/19）。

| 序列 | 方法 | 轨迹 | A：对齐到 RTK | B：对齐到检查点 | B 的最大误差 |
|---|---|---|---|---|---|
| construction_seq2 | FAST-LIO2 | 实时 | 0.091 | 0.046 | 0.076 |
| | Voxel-SLAM 第 1 次 | 实时 | 0.103 | 0.050 | 0.116 |
| | Voxel-SLAM 第 2 次 | 实时 | 0.108 | 0.051 | 0.119 |
| | Voxel-SLAM 第 1 次 | 最终 | 0.074 | 0.040 | 0.088 |
| | Voxel-SLAM 第 2 次 | 最终 | 0.076 | 0.040 | 0.090 |
| stadtgarten_seq2 | FAST-LIO2 | 实时 | 0.315 | 0.218 | 0.410 |
| | Voxel-SLAM（两次相同） | 实时 | 0.251 | 0.179 | 0.348 |
| | Voxel-SLAM（两次相同） | 最终 | 0.214 | 0.145 | 0.296 |

stadtgarten_seq2 的两次 Voxel-SLAM 运行，最终轨迹文件逐字节相同；construction_seq2 的两次差 0.1–0.5 cm，这条序列有回环线程参与。

construction_seq2 按环境分组（对齐 B / 对齐 A）：

| 方法、轨迹 | 室外 (3) | 过渡 (2) | 室内 (11) |
|---|---|---|---|
| FAST-LIO2 实时 | 0.057 / 0.036 | 0.030 / 0.040 | 0.045 / 0.107 |
| Voxel-SLAM 实时（第 1 次） | 0.071 / 0.027 | 0.043 / 0.027 | 0.044 / 0.123 |
| Voxel-SLAM 最终（第 1 次） | 0.055 / 0.029 | 0.037 / 0.041 | 0.035 / 0.086 |

对齐 A 在室内的误差是室外的 3–4 倍：RTK 只在室外有，室内的位置靠刚体变换外推过去。

## 和 RTK 自身精度的对比

RTK 没有姿态，所以把天线位置换到底座中心时，杆臂（约 0.27 m）的方向用的是对齐后的 SLAM 姿态；除此之外这一栏和 SLAM 无关。只统计静止时段内至少有 5 个固定解历元（状态 4，标称标准差 ≤ 0.10 m）的检查点。

| 序列 | 固定解占比 | RTK 可用的检查点 | RTK 自身 | 同样这些点上：Voxel-SLAM 最终（B） | FAST-LIO2（B） |
|---|---|---|---|---|---|
| construction_seq2 | 23% | 3 / 16（全在室外） | 0.015 | 0.055 | 0.057 |
| stadtgarten_seq2 | 35% | 6 / 19 | 0.476 | 0.188 | 0.255 |

stadtgarten_seq2 的 6 个点分成两类：

| 检查点 | RTK 自身误差 | 历元数 | Voxel-SLAM 最终（B） | FAST-LIO2（B） |
|---|---|---|---|---|
| 4401 | 0.027 | 178 | 0.296 | 0.410 |
| 4400 | 0.052 | 165 | 0.268 | 0.359 |
| 4013 | 0.049 | 149 | 0.086 | 0.121 |
| 4202 | 0.045 | 136 | 0.089 | 0.132 |
| TS009 | **0.261** | 166 | 0.125 | 0.168 |
| TS010 | **1.133** | 15 | 0.150 | 0.179 |

- 前 4 个点：RTK 2.7–5.2 cm，比 SLAM 准。
- TS009、TS010：接收机报告的是固定解、标称标准差在 0.10 m 以内，实际偏了 0.26 m 和 1.13 m。也就是说，**这条序列上不能只凭 RTK 的状态标志判断它可不可信**。
- 其余 13 个点没有固定解，只有 SLAM 能给出位置。

这也解释了 stadtgarten_seq2 的对齐 A 为什么差：拟合时有 134–142 个历元因为残差超过 0.5 m 被剔除，剩下的残差均方根仍有 0.17–0.23 m（construction_seq2 是 0.045–0.050 m）。

## 运行情况

| | construction_seq2 | stadtgarten_seq2 |
|---|---|---|
| 最终位姿数 / 扫描数 | 5862 / 5878 | 8454 / 9216（IMU 比激光早结束 58 s，FAST-LIO2 是 8631） |
| 初始化 | 一次成功 | 重置 17 次，开头 17 s 没有位姿 |
| 回环 | 候选 75–81 个，接受 14 个 | 候选 62 个，接受 0 个 |
| 结束时全局优化的关键帧数 | 351 | 460 |
| 全局优化 + 写文件耗时 | 约 6 s | 6–8 s |
| CPU 平均（100% = 1 核） | 47–55% | 39% |
| 内存峰值 | 1.87 GB | 2.15 GB |
| FAST-LIO2 对照 | CPU 51%，内存 0.22 GB | CPU 49%，内存 0.27 GB |

这和之前对重访情况的实测一致：construction_seq2 有 35% 的位姿属于重访，回环起了作用；stadtgarten_seq2 只有 2%，没有回环被接受，它的最终轨迹比实时轨迹好，靠的是全局 BA。

## 没有做到的和要注意的

- **单帧耗时没有数据。** Voxel-SLAM 上游把打印耗时的那行注释掉了，我没有改它。能确认的只是：实时位姿的发布时刻和扫描结束时刻99% 相差在 ±10 ms 以内，处理没有积压。
- **实时轨迹是从 TF 取的。** Voxel-SLAM 没有里程计话题，唯一的逐帧位姿是 TF `/camera_init → /aft_mapped`，时间戳是发布时刻而不是扫描时刻。我把每个位姿的时间戳换成了对应扫描的结束时刻（两者相差 ±10 ms）。初始化成功之前发布的位姿属于被重置掉的坐标系，已丢弃。
- **每个设置只跑了 1–2 次，检查点只有 16 和 19 个。** construction_seq2 上两种方法实时轨迹差 0.4–0.5 cm，和两次重复之间的差是一个量级，不能说谁更好。
- **FAST-LIO2 的数字是 12 月 11 日的**，同一个 FAST_LIO 提交，但镜像后来加了 GTSAM 和 Voxel-SLAM，没有重跑确认。
- **官方脚本的交叉验证全部通过**：10 个评测结果，和数据集自带脚本的 SE3 误差之差最大 0.28 mm。
- 另外两条序列（construction_seq1、stadtgarten_seq1）还没跑；多会话建图和重定位没有测。

## 复现

```bash
star build
star fetch rtk_slam --seq construction_seq2 stadtgarten_seq2
star run voxel_slam --seq construction_seq2 stadtgarten_seq2
star eval <run_id> ...        # 同时评测实时和最终两条轨迹
star report <run_id> ...
```

运行目录：`voxel_slam_construction_seq2_20261214-092249`、`voxel_slam_construction_seq2_rep2`、`voxel_slam_stadtgarten_seq2_20261214-093327`、`voxel_slam_stadtgarten_seq2_rep2`、`fast_lio_construction_seq2_20261211-103652`、`fast_lio_stadtgarten_seq2_20261211-104726`。

片段 `smoke`（145 s）上 Voxel-SLAM 的结果：3/3 检查点，实时 A 0.060 / B 0.040 m，最终 A 0.059 / B 0.038 m。
