# 进度

## 2026-12-11
- 核实了 RTK-SLAM 数据集、FAST_LIO 和 BALM 上游，结果见 `datasets/rtk_slam/README.md` 和 `docs/licenses.md`
- 起草了实施计划 `docs/plan.md`
- **等待确认**：plan.md 中的待确认问题（ROS 版本、验收序列、首检查点对齐的定义、冒烟数据来源）

## 2026-12-11（确认后）
- 用户确认：Noetic；验收 construction_seq2 + stadtgarten_seq2；冒烟数据用 Range 精简下载 + CI 缓存
- 对齐 A 改为：SLAM 天线轨迹与 RTK 固定解做 SE(3) 对齐后，评估检查点误差
- 待办：CI 推到哪个 GitHub 仓库（到第 7 步时再问）
