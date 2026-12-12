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
- 重新跑了一次 smoke 片段（run `demo_live`），结果与上次一致；做了两个视频放在 `docs/media/`，说明见 `docs/results/phase1.md`
