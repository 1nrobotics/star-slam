# RTK-SLAM 数据集核实记录

核实日期：2026-12-11。来源缩写：
- **SITE** = https://rtk-slam-dataset.github.io
- **HF** = https://huggingface.co/datasets/Willyzw/rtk-slam-dataset（数据集卡片 + `/api/datasets/.../tree` 文件列表）
- **REPO** = https://github.com/Willyzw/rtk-slam-eval，核实时为 commit `f2921a58`（2026-04-04）
- **PAPER** = arXiv:2604.07151v1（2026-04-08）
- **BAG** = 用 HTTP Range 读取 `ros1/construction_seq2.bag` 的头部、索引和 3 个 chunk（约 6 MB）后自行解析，没有下载整包

标 **[未核实]** 的条目需要拿到完整数据后再确认。

## 1. 下载方式

- 数据只托管在 Hugging Face，不需要申请权限（not gated）。下载地址格式为 `https://huggingface.co/datasets/Willyzw/rtk-slam-dataset/resolve/main/<path>`，支持 HTTP Range。
- 每个序列提供三种格式：
  - **ROS1 `.bag`**：`#ROSBAG V2.0`，chunk 没有压缩
  - **ROS2 `.db3`**：sqlite3 格式，由 `rosbags` 库转出，不是 mcap
  - **扩展 EuRoC zip**：兼容 OKVIS2-X

| 序列 | ROS1 .bag | ROS2 .db3 | EuRoC zip | 时长 | 轨迹长度 | 检查点数 |
|---|---|---|---|---|---|---|
| stadtgarten_seq1 | 29.9 GB | 30.3 GB | 17.4 GB | 26:42 | 1.04 km | 36 |
| stadtgarten_seq2 | 16.6 GB | 16.8 GB | 9.7 GB | 14:36 | 0.46 km | 19 |
| construction_seq1 | 13.0 GB | 13.2 GB | 7.5 GB | 12:21 | 0.48 km | 16 |
| construction_seq2 | 10.5 GB | 10.7 GB | 6.1 GB | 9:59 | 0.39 km | 16 |

- 全部文件约 182 GB。**没有小于 1 GB 的序列或分段。**
- 体积主要来自相机图像。ROS1 bag 里相机 chunk 和 LiDAR/IMU chunk 是分开的，而文件末尾的索引记录了每个 chunk 的偏移和它包含哪些 topic。因此可以按 Range 只下载 LiDAR/IMU/GNSS 所在的 chunk，拼成一个精简 bag（见 docs/plan.md）。

## 2. 许可证

| 对象 | 许可证 | 来源 |
|---|---|---|
| 数据集 | **CC BY 4.0** | HF 卡片 `license: cc-by-4.0` |
| 网站 | CC BY-SA 4.0 | SITE 页脚 |
| 评测代码 rtk-slam-eval | **没有 LICENSE 文件**（GitHub API 返回 `license: null`，默认保留所有权利） | REPO |

## 3. 消息格式

Topic 列表在 HF 卡片、ROS2 `metadata.yaml` 和 BAG 连接记录三处一致：

| Topic | 类型 | 频率 |
|---|---|---|
| `/livox/lidar` | `livox_ros_driver/CustomMsg`（**driver v1**；ROS2 中为 `livox_ros_driver/msg/CustomMsg`，也不是 v2） | 10 Hz |
| `/livox/points` | `sensor_msgs/PointCloud2` | 10 Hz |
| `/livox/imu` | `sensor_msgs/Imu` | 200 Hz |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage`（jpeg，1600×1200） | 20 Hz |
| `/gnss/fix` | `sensor_msgs/NavSatFix` | 10 Hz |

**CustomMsg（v1）**，BAG 中 md5 为 `e4d6829bdfe657cb6c21a746c86b21a6`：
- `frame_id = livox_lidar`，每帧约 20256 个点
- `timebase` 等于 header stamp（单位 ns）
- `offset_time` 单位为 **ns**，取值 0 ~ 1.002e8，即约 100 ms

**PointCloud2**：
- `point_step = 28`，字段为：

  | 字段 | 偏移 | 类型 |
  |---|---|---|
  | x, y, z | 0, 4, 8 | f32 |
  | intensity | 12 | f32 |
  | tag | 16 | u32 |
  | line | 20 | u32 |
  | offset_time | 24 | u32 |

- 每点时间存在 `offset_time` 字段（UINT32，**ns**，相对于 header stamp）
- 点云不是 dense 的：存在 tag=192、坐标为 (0,0,0) 的无效点

**IMU**：
- `frame_id = livox_imu`
- 加速度已经是 **m/s²**，静止时 |a|≈9.81，说明发布前已从 Livox 原生的 g 换算过
- 角速度单位 rad/s，orientation 全为 0
- **注意**：IMU header stamp 在 bag 中存在少量回退。抽样的一个 chunk 里 1888 条中有 9 条 dt<0，最小为 −4.3 ms。原因 [未核实]。LiDAR 时间戳是单调的。

**时间同步**：LiDAR 和 IMU 通过 PPS 与 GNSS 时间硬同步，时间戳是 Unix 秒（PAPER §3.2）。

**结论**：ROS1 bag 中 `/livox/lidar` 的类型正是 FAST_LIO `main` 分支编译依赖的 `livox_ros_driver::CustomMsg`。走 ROS1 时**不需要做任何消息转换，也不需要换算 IMU 单位**。

## 4. 标定文件

文件为 REPO `calib/calib.yaml`（Kalibr 风格），PAPER Table 2 也有对应内容。

- **`T_lidar_imu`**：旋转为单位阵，t = [-0.011, -0.023, 0.044] m。文件注释为 "LiDAR -> IMU (Livox MID360 manual, rotation = identity)"。它和 FAST_LIO `mid360.yaml` 的 `extrinsic_T: [-0.011, -0.02329, 0.04412]` 是同一组手册值，后者精度更高。
- **`reference_offsets`**：在 IMU 坐标系下、以 IMU 原点为起点，来源为 CAD：
  - `base_center: [-0.073, -0.023, -0.172]`：底座中心，也就是对准检查点的点（PAPER 图 2），即杆臂
  - `gnss_antenna_phase_center: [0.023, -0.023, 0.090]`
- **cam0**：
  - pinhole 内参 + radtan 畸变
  - `T_cam_imu`
  - `timeshift_cam_imu = -0.0206 s`（bag 中的图像时间戳已经做过这项补偿）
  - 外参方向的命名在论文和文件之间有歧义 [未核实]。第一、二阶段都不用相机。

## 5. 检查点真值

- **文件**：REPO `ground_truth/<seq>.csv`
- **表头**：`point_id,easting,northing,height,env,timestamp`
  - 示例行：`4000,512672.397,5403255.195,254.648,outdoor,1762267545.502774`
- **坐标系**：UTM 32N / ETRS89
  - height 的高程系统 [未核实]：评测代码里写死了约 48.2 m 的偏移
- **`env`**：取值为 outdoor、transition 或 indoor
- **`timestamp`**：表示该检查点被访问的时刻（传感器时间）
  - 作者的做法是先在 SLAM 轨迹上检测静止时段，再与检查点匹配，得到这张查找表，所有方法共用
  - **检测静止时段的代码没有公开**，只发布了结果时间戳
- **测量方式**：GNSS 静态控制点 + Leica TS16 全站仪导线测量，精度 <1 cm
  - 采集时手持设备的底座中心对准检查点并保持静止
- **检查点数量**：36 / 19 / 16 / 16，共 87 个。同一场景内不同序列的 point_id 有重复。

## 6. 自带评测脚本（REPO `eval/eval.py`，Python）

**输入**：
- `trajectories/<method>/<seq>/traj_offline.txt`，必需，TUM 格式
- `traj_online.txt`，可选
- `enu_origin.json`，内容为 `[lat, lon, alt]`

**要求**：轨迹位置必须是**底座中心**在**以 GNSS 为原点的局部 ENU 坐标系**下的位置。

**流程**：
1. 对每个检查点取时间上**最近的单个位姿**，要求 |dt| ≤ 2 s，否则丢弃该检查点（不做插值）
2. ENU z 减去 48.22 → 按 `enu_origin` 转为大地坐标 → 转为 UTM（GRS80，中央经线 9°）
3. **Absolute**：不做任何对齐，直接算 3D RMSE
4. **SE3**：只对 offline 轨迹计算，且需要至少 3 个点。用 Kabsch/Umeyama 做刚体拟合（无尺度），然后算 RMSE
5. **Gap** = (Absolute − SE3) / Absolute
6. 另外还计算单独使用 RTK（`rtk.txt`）时的误差作为参考

**和本项目的关系**：
- FAST-LIO2 输出的是自己的局部坐标系，**Absolute 一栏对它没有意义，只有 SE3 一栏能用于交叉验证**。
- 要喂给官方脚本，需要给定 `enu_origin`。另外 UTM 投影存在约 0.9996 的尺度因子：在 500 m 范围内约 20 cm，刚体拟合吸收不了这部分。所以我们自己的评测也要在 ENU 切平面坐标系下做（GT 先转到 ENU），这样才能和官方 SE3 的数值对得上。

## 7. 场景与参考结果

- **Stadtgarten（seq1/2）**：开阔公园，含一段 30 m 的地下通道
- **Construction Hall（seq1/2）**：室外 → 室内 → 室外，室内段约 400 s / 150 m 没有 GNSS

作者没有给出纯 FAST-LIO2 的结果。最接近的参考是 FAST-LIO-SAM 不使用 RTK（"SLAM-only"）时的 SE3 对齐 ATE（PAPER Table 5），是否开启回环 [未核实]：

| 序列 | SE3 ATE |
|---|---|
| Stadtgarten 1 | 61.5 cm |
| Stadtgarten 2 | 26.4 cm |
| Construction 1 | 31.4 cm |
| Construction 2 | 12.2 cm |

## 8. 引用

```bibtex
@article{zhang2026rtkslam,
  title={An RTK-SLAM Dataset for Absolute Accuracy Evaluation in GNSS-Degraded Environments},
  author={Zhang, Wei and Ress, Vincent and Skuddis, David and Soergel, Uwe and Haala, Norbert},
  journal={The International Archives of the Photogrammetry, Remote Sensing and Spatial Information Sciences},
  year={2026}
}
```

HF 卡片和 REPO 的 README 里写的是 `zhang2025rtkslam` / ISPRS Annals 2025，和上面不一致；以哪个为准 [未核实]。
