# M3DGR 走廊序列核实记录

核实日期：2026-12-22。真实的长走廊，机器人上装着 Mid-360，用来回答「走廊退化时我们的系统会怎样」：在这之前，按方向判断退化的代码只在自检的合成走廊里触发过。结果在 [docs/results/m3dgr.md](../../docs/results/m3dgr.md)。

来源缩写：
- **REPO** = https://github.com/sjtuyinjie/M3DGR，commit `5fc892c84defef42feb2418f7d38897bef40f490`（README、`calibration.md`、`checksums.txt`、`ArUco_evaluate.py`）
- **ISSUE** = 同一仓库的 issue
- **BAG** = 下载 Corridor01、Corridor02 后自己读 bag 得到的

标 **[未核实]** 的条目没有独立的来源可以核对。

## 1. 是什么

| 事项 | 结果 | 来源 |
|---|---|---|
| 平台 | 轮式地面机器人，上面有 Livox Mid-360 和 Avia、相机、轮式里程计 | REPO |
| 内容 | 我们只用 `LiDAR_Degeneration` 里的 Corridor01、Corridor02（长走廊）。同一类里还有 Elevator01，没有用 | REPO |
| 路线 | 两条都绕同一圈走廊（约 65 m × 50 m 的矩形）走一圈回到起点，**方向相反**；Corridor01 还进出了一条约 55 m 的支路 | BAG（轮速 + 陀螺仪积分） |
| 真值 | **只有首尾两个时刻的相对位姿**（同一块 ArUco 标定板），没有逐帧轨迹 | REPO、ISSUE #4、#44 |
| 录制时间 | 2025-01-21（bag 里的时间戳），两条相隔约 1.5 分钟，中间机器人没有动过 | BAG |

## 2. 许可证

仓库是 **MIT**（`LICENSE`）。这份许可证是不是也覆盖数据，仓库里没有写明。**[未核实]** 所以数据只下载到 `$STAR_DATA_ROOT/m3dgr/`，不进仓库、不再分发；要分发片段、转换后的 bag 或渲染的视频之前先确认。

## 3. 下载和转换

```
star fetch m3dgr --seq Corridor01 Corridor02      # 或 --seq all（11.8 GB，转换后另占 2.7 GB）
```

- 不需要申请权限，用的是 REPO README 里的 OneDrive 分享链接。OneDrive 可能改网页的行为，失败时用浏览器打开 `manifest.yaml` 里的链接，把文件放到 `$STAR_DATA_ROOT/m3dgr/raw/`。注意：放进去的文件不会再校验。
- 转换：只留 Mid-360 和它的 IMU，话题改名为 `/livox/lidar`、`/livox/imu`（改名的原因见 [TudoRun](../tudorun/README.md) 第 3 节）。消息内容不改。
- 命令还会取 REPO 的固定 commit（只取根目录的文件），给第 6 节的官方脚本用。

**Corridor01 的 sha256 和官方列表不一致**：

| | Corridor01.bag | Corridor02.bag |
|---|---|---|
| 大小 [字节] | 6860418551 | 4961140985 |
| `checksums.txt` | `172f63a8…` | `f6ac8ab3…` |
| OneDrive 上实际的文件 | `c6200a18…`（完整下载 2 次，相同） | `f6ac8ab3…` |

两次下载相同，所以不是传输损坏，而是 OneDrive 上的文件不是官方列表里的那一个。原因不知道。能查的都正常：大小和时长与 README 相符，索引和所有消息都能读，雷达和 IMU 没有断，结尾时机器人停在标定板前。网盘的另一份（阿里云盘）没有对比。**[未核实]** `manifest.yaml` 里固定的是实际文件的 sha256，官方的也记在旁边。

## 4. 传感器数据（BAG）

| | Corridor01 | Corridor02 |
|---|---|---|
| 时长 | 403.9 s | 293.4 s |
| 雷达 | 4039 个扫描，10 Hz，没有丢帧 | 2934 个，同左 |
| IMU | 80778 条，200 Hz，没有空档 | 58672 条，同左 |
| 开头静止 / 结尾静止 | 前 4.0 s / 394.2 s 以后 | 前约 7.5 s（开头 2 s 有轻微扰动）/ 285.3 s 以后 |
| 路程（轮速积分） | 331.5 m | 229.9 m |

- 雷达消息是 `livox_ros_driver2/msg/CustomMsg`，每个扫描约 20000 点，首尾相接。
- **加速度单位是 g**（静止时模长 0.998）。
- **雷达向前倾约 28°**：静止时加速度方向在它的 IMU 系里约 (−0.470, −0.016, 0.882)。
- 同步是软件同步（REPO）。
- 外参：雷达到 IMU 用 `calibration.md` 的值 (−0.011, −0.02329, 0.04412) m、无旋转，和我们的配置一样。REPO 作者自己跑 FAST-LIO2 的 Mid-360 参数和我们的配置也一样，所以**没有为这个数据集改任何配置**。
- 相机到雷达的外参只在换算真值时用。用两个 IMU 的重力方向核对，差 2.6°（两条序列相同）：可能是外参，也可能是加速度计零偏，分不开。它对第 6 节的影响是真值平移的厘米级。

## 5. 真值

官方文件是一个 R 和一个 t，没有写方向和坐标系。用彩色相机的首尾图像自己解了标定板的位姿来核对（`board_poses.py` → `board_poses.yaml`；4 张图的重投影误差 0.2–0.4 像素）：

- 官方的 R、t 是**彩色相机光学坐标系里的 `last_T_first`**（把首帧坐标变到末帧）。
- Corridor02：我们解的和官方差 0.23° 和 2.6 mm。对得上。
- Corridor01：差 1.07° 和 10.5 mm，结尾静止的整段时间都是这样，比图像噪声（约 0.09°）大得多，换哪两张图也凑不出来；它写的时长 383 s 也和 403.9 s 对不上。原因不知道。**[未核实]** 可能和第 3 节的文件不一致有关。
- 标定板的格子边长没有公布。取 4 cm 时 Corridor02 的平移和官方一致。**[未核实]**

两条序列看的是同一块板，板没有移动过的话（Corridor01 末帧和 Corridor02 首帧解出的位姿差 0.19° 和 2 mm），就能算出两条序列之间的位姿，用来评测「在 Corridor01 的地图里定位 Corridor02」的起点和终点。

## 6. 怎么评测

```
python -m star.eval.ends <run> --seq Corridor01                      # 首尾误差
python -m star.eval.ends <run> --seq Corridor02 --map-run <建图的 run> --map-seq Corridor01   # 带地图定位
```

- **首尾误差（`drift`）**：`inv(首帧位姿) · 末帧位姿`，和换算到我们的位姿坐标系（Mid-360 的 IMU）里的 `first_T_last` 比。分水平和竖直两部分。轨迹的首、末位姿不在机器人静止的时间内时不给数。
- **官方脚本的数（`official`）**：`ArUco_evaluate.py` 把 `inv(首) · 末` 直接和文件里的数比，方向和坐标系都没有换。所以**完美的轨迹在它那里也不是 0**：

| | 完美轨迹的平移误差 | 完美轨迹的旋转误差（矩阵差的 Frobenius 范数） |
|---|---|---|
| Corridor01 | 0.04 m | 0.30 |
| Corridor02 | 0.19 m | 0.96 |

  我们同时报告这个数，只用来和别人的结果比。米级的漂移受它影响不大；0.2 m 以下的平移误差和所有旋转误差用官方的数比没有意义。加 `--official-python <装了 evo、colorama、tabulate 的 python>` 会运行没有改过的官方脚本，和我们算的对数，不一致就报错退出。
- 首尾误差**不是 ATE**：中间走歪了又抵消回来的看不出来。两条路线都回到起点，建图时 `star`、`slam` 能在终点闭环，它们的最终轨迹首尾误差小只说明闭环对了。要看走廊里的漂移，看 `lio` 和没有闭环之前的部分。
- 真值本身的误差约 1° 和 1 cm，厘米级的差别不要解读。

## 7. 看过但没有用的数据

| 数据 | 内容 | 没有用的原因 |
|---|---|---|
| M3DGR Elevator01 | 同一机器人坐电梯，12 GB | 是换楼层，不是走廊；以后可以用 |
| [M2TD](https://github.com/longlongzxl/M2TD)，[GEODE](https://github.com/PengYu-Team/GEODE_dataset) | 隧道 / 地铁隧道 | GEODE 有全站仪真值，但没有 Mid-360，GitHub 上没有许可证；M2TD 有 Mid-360，但只在百度网盘，许可证说法互相矛盾 |
| DegLoc（Hugging Face） | 走廊，Avia | 没有真值，雷达不同 |
| [Elevator-LIO](https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset) | Mid-360，20 条，跨楼层 | 读到的部分没有提真值；CC BY 4.0，以后测「楼层相似」可以用 |
