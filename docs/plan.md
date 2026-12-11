# star-slam 实施计划（2026-12-11 已确认）

已确定的决定：ROS1 Noetic + FAST_LIO main@7cc4175d；`star run` 支持 4 条序列，验收用 construction_seq2 和 stadtgarten_seq2；冒烟数据在 CI 里用 Range 精简下载并缓存；对齐 A 改为与 RTK 轨迹对齐。

## 关键结论（来自核实）

1. **ROS1 Noetic 是阻力最小的路线**：
   - 数据集 ROS1 bag 里是 `livox_ros_driver`（v1）CustomMsg，IMU 已经是 m/s²
   - FAST_LIO `main` 分支是 ROS1，编译依赖正好是 v1 driver
   - BALM2 只支持 ROS1
   - 按这条路线，主流程不需要任何消息转换
   - FAST_LIO 的 ROS2 分支在超实时回放时会丢 IMU 消息（队列深度只有 10），风险更高
2. **转换工具仍然要做**（按任务要求，带单元测试），作为通用的数据适配层。主流程不依赖它。
3. **FAST_LIO 不需要打补丁**：
   - 用 `rosbag record` 录制 `/Odometry`（IMU 位姿，时间戳为 scan end）和 `/cloud_registered_body`（IMU 系下的去畸变点云）
   - 离线导出 TUM 轨迹、逐帧 PCD 和 BALM2 位姿文件
   - 单帧耗时取自 FAST_LIO 自己的 `runtime_pos_log`（`fast_lio_time_log.csv`）
4. **BALM2 一定需要补丁**（第二阶段）：
   - 数据路径写死在代码里
   - 运行时会用 `cin` 交互等待输入
   - 结果不落盘
5. **没有小于 1 GB 的官方文件**，冒烟测试的数据需要自己裁剪（见待确认问题 4）。

## 仓库结构

```
star-slam/
├── LICENSE                     Apache-2.0
├── third_party/FAST_LIO        submodule, pin 7cc4175d (main, 2024-07-23)
├── third_party/BALM            submodule（第二阶段）
├── third_party/livox_ros_driver  submodule（FAST_LIO 编译依赖，只用其消息定义）
├── patches/                    GPL-2.0，构建时 git apply
├── docker/Dockerfile           ros:noetic-ros-base + PCL/Eigen，catkin 编译 submodule
├── configs/rtk_slam/fast_lio_mid360.yaml   每个参数注释来源
├── star/                       Python 包（宿主机 CLI + 容器内工具）
│   ├── cli.py                  star fetch/run/eval/report
│   ├── data/rtk_slam.py        下载（含 Range 精简下载）、校验
│   ├── convert/                livox v1<->v2、PointCloud2->CustomMsg、ROS1<->ROS2 bag、IMU g->m/s²
│   ├── export/                 bag -> TUM / 地图 PCD / 逐帧 PCD + BALM 位姿文件
│   ├── eval/checkpoints.py     静止检测、杆臂、两种对齐、误差表
│   ├── eval/official.py        调用官方 eval.py 做交叉验证
│   └── profile.py              CPU/内存采样，耗时 p50/p99
├── tests/                      pytest 单元测试（宿主机可直接跑，不需要 ROS）
├── datasets/rtk_slam/README.md
├── docs/{plan,progress,licenses}.md
└── .github/workflows/ci.yml
```

转换工具基于纯 Python 的 `rosbags` 库读写 ROS1/ROS2 bag。这样转换和评测可以在宿主机或 CI 上直接运行，不依赖 ROS；只有 FAST_LIO 和 BALM 在容器里运行。

## 命令

```
star fetch rtk_slam --seq construction_seq2 [--slim]   # --slim：按 Range 只下载 LiDAR/IMU/GNSS chunk
star run   fast_lio --seq construction_seq2            # docker 内回放 + 录制 + 导出，结果放在 $STAR_DATA_ROOT/runs/<run_id>/
star eval  <run_id>                                    # 检查点误差 + 和官方脚本交叉验证
star report <run_id...>                                # 生成 Markdown 汇总表（误差 + 性能）
```

运行目录内容：
- `traj_tum.txt`（IMU 位姿）
- `traj_base_tum.txt`（底座中心位姿）
- `map.pcd`
- `scans/full{i}.pcd` + `alidarPose.csv`（BALM2 格式，按关键帧间隔抽样）
- `timing.csv`、`resources.csv`
- `config.yaml`（本次运行实际生效的配置，含 submodule commit）

## 评测（检查点模式）

1. **识别静止时段**
   - 根据 IMU 角速度和加速度方差，加上轨迹速度阈值，检测静止时段
   - 和 GT CSV 自带的检查点时间戳交叉检查（报告每个检查点是否落在检测到的静止段内）
   - 每个检查点的估计位置取其静止段内位姿的均值
   - GT 时间戳所在位置检测不到静止段时，退回到官方做法：取时间上最近的位姿
2. **杆臂换算**：`p_base = p_imu + R_imu · [-0.073, -0.023, -0.172]`
3. **坐标系**：GT 的 UTM 坐标转成大地坐标，再转到以首个检查点为原点的 ENU 切平面，避开 UTM 尺度因子
4. **两种对齐**：
   - **A（RTK 对齐）**：把 SLAM 轨迹换算到 GNSS 天线相位中心（杆臂 `[0.023, -0.023, 0.090]`），和 RTK 固定解按时间插值配对，做 SE(3) 拟合，再用拟合结果评估检查点处底座中心的误差
     - RTK 位置换算到和 GT 相同的 ENU 坐标系，高程系统差异（约 48 m）要先核实再处理
     - 只使用固定解（status 的具体含义待用数据核实）
   - **B**：用全部检查点做 SE(3) 对齐（Umeyama，无尺度）
   - 两种对齐都输出逐点误差、RMSE、均值和最大值，并按 env 列（outdoor/indoor/transition）分组统计
5. **交叉验证**：
   - 用最近邻取点的方式生成官方脚本要求的输入格式，调用官方 `eval.py`
   - 要求它的 SE3 结果与我们在相同取点方式下的 B 对齐结果一致，误差在 1 mm 以内

## CI（GitHub Actions）

- **job 1**：在宿主机跑 pytest（转换工具、评测、导出逻辑）
- **job 2**：docker build（缓存镜像层）
- **job 3**：冒烟测试
  - 先运行 `star fetch --clip smoke`，然后 `star run`，最后 `star eval`
  - 检查：轨迹非空、帧数合理、片段内检查点的误差低于一个宽松阈值

## 步骤与提交顺序

| # | 内容 | 验收 |
|---|---|---|
| 0 | git init、LICENSE、文档骨架（本次） | — |
| 1 | Dockerfile + submodule，容器内编译 FAST_LIO | `star build` 成功 |
| 2 | 数据下载（全量 + slim），含 sha 校验 | 能拉下 construction_seq2 |
| 3 | 转换工具 + 单元测试 | pytest 通过 |
| 4 | `star run`：回放、录制，导出 TUM、地图和逐帧数据，记录性能 | 一条序列跑通 |
| 5 | `star eval`：静止检测、杆臂、两种对齐 + 官方交叉验证 | 和官方 SE3 结果一致 |
| 6 | `star report`，4 条序列全部跑通 | 误差表 |
| 7 | CI + 冒烟数据 | CI 全绿 |
| 8 | 第一阶段验收 → 写 docs/balm_notes.md → 等确认 | — |

## 第二阶段预告（只作说明，暂不实施）

- 使用 **BALM2**（仓库根目录，即 `balm2` 包），而不是 BALM-old。v1 是在线 LOAM 后端，不是离线 BA。
- 输入：
  - `alidarPose.csv`：每帧 4 行，4×4 行主序矩阵，右下角那个元素存放时间戳
  - `full{i}.pcd`：body 系点云
- 需要的补丁：
  - 数据路径参数化
  - 去掉 `cin` 交互
  - 把结果位姿写到文件
  - 修复 #48 内存泄漏（视情况）
- 它的 Hessian 是稠密的，需要抽关键帧。几百帧可以；几千帧以上可能要考虑 HBA。
- 详细内容在第一阶段验收后写入 `docs/balm_notes.md`。
