# 第一阶段结果：FAST-LIO2 × RTK-SLAM（2026-12-11）

镜像 star-slam:dev，FAST_LIO@7cc4175d，配置 configs/rtk_slam/fast_lio_mid360.yaml，1 倍速回放，机器 20 核 / 30 GB。

| run | sequence | checkpoints | A: RTK-aligned RMSE 3D / h / v [m] | B: SE(3) RMSE 3D [m] | official SE3 [m] (Δ vs ours, nearest-pose) | frame p50 / p99 [ms] | CPU mean [%] | peak RSS [MB] |
|---|---|---|---|---|---|---|---|---|
| fast_lio_construction_seq2_20261211-103652 | construction_seq2 | 16/16 | 0.091 / 0.067 / 0.062 | 0.046 | 0.049 (0.03 mm) | 8.5 / 12.2 | 51 | 218 |
| fast_lio_stadtgarten_seq2_20261211-104726 | stadtgarten_seq2 | 19/19 | 0.315 / 0.271 / 0.160 | 0.218 | 0.221 (0.24 mm) | 7.5 / 12.1 | 49 | 274 |

**说明**

- **A**：SLAM 轨迹换算到天线位置后，与 RTK 固定解做 SE(3) 对齐（只用 status=4、std ≤ 0.10 m 的历元，残差超过 0.5 m 的剔除后重新拟合一次），再评估检查点处底座中心的误差。
- **B**：用全部检查点做 SE(3) 对齐。
- **取点**：都取静止段内的均值。两条序列的 GT 访问时刻 35/35 都落在检测到的静止段内。
- **官方交叉验证**：原样运行 rtk-slam-eval 的 `eval.py`，和我们在相同取点方式（最近位姿）、相同高程常数（48.22 m）下的结果对比。
  - SE3 一栏，两条序列的差值分别为 0.03 mm 和 0.24 mm。
  - 无对齐一栏（对应我们的对齐 A），差值分别为 0.07 mm 和 0.39 mm。
- **参考**：论文 Table 5 中 FAST-LIO-SAM 不用 RTK 时的 SE3 ATE，Construction 2 为 12.2 cm，Stadtgarten 2 为 26.4 cm。它的检查点取点方式和我们不同，仅供量级参考。

construction_seq2 按环境分组：

| 对齐 | 室外 (3) | 过渡 (2) | 室内 (11) |
|---|---|---|---|
| A | 0.036 | 0.040 | 0.107 |
| B | 0.057 | 0.030 | 0.045 |

在室内段，对齐 A 的误差约为对齐 B 的 2 倍。原因是 RTK 固定解只在室外段有，室内超过 400 s 的漂移只能靠刚体变换外推过去；而对齐 B 直接用室内检查点约束。
