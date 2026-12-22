# 第三方许可证

| 组件 | 引入方式 | 许可证 | 备注 |
|---|---|---|---|
| star-slam（本仓库） | — | Apache-2.0 | |
| FAST_LIO (hku-mars) | submodule `third_party/FAST_LIO` | GPL-2.0 | 自带的 submodule ikd-Tree 也是 GPL-2.0；内置的 IKFoM_toolkit 使用 BSD-3 风格声明（HKU、Universität Bremen） |
| Voxel-SLAM (hku-mars) | submodule `third_party/Voxel-SLAM` | GPL-2.0（仓库根目录 LICENSE） | `package.xml` 中写的是 `TODO`；只编译其中的 `VoxelSLAM` 包 |
| GTSAM 4.0.3 (borglab) | 构建镜像时从源码编译，不放进仓库 | BSD | Voxel-SLAM 和 `ros/star_slam`（位姿图）的依赖 |
| BALM (hku-mars) | submodule `third_party/BALM`（`5dc1bf9`） | GPL-2.0（仓库根目录 LICENSE） | `package.xml` 中写的是 `TODO`。不编译它的包，`ros/star_slam` 把 `bavoxel.hpp` 和 `tools.hpp` 当头文件库用 |
| HBA (hku-mars) | submodule `third_party/HBA`（`a0cdd47`） | GPL-2.0 | 离线全局 BA，`star refine hba`；独立程序，通过文件交互 |
| `ros/star_slam`（本仓库） | — | **GPL-2.0**（2026-12-14 确认；全文在 `ros/star_slam/LICENSE`，根目录的 LICENSE 是 Apache-2.0，不适用于这个目录） | 编译时包含 BALM 的头文件，属于 BALM 的衍生作品，所以不是 Apache-2.0 |
| PCL、Eigen、Ceres（Ubuntu 20.04 的包） | 镜像里 apt 安装 | BSD / MPL-2.0 / BSD | `ros/star_slam` 的回环验证用 PCL 的 GICP；Ceres 是 HBA 的依赖 |
| STD (hku-mars) | **未引入** | 不明确 | 仓库的 LICENCE 文件是 GPL-2.0，README 写「仅限个人和学术使用，商用请联系」，两者矛盾；并且它需要 Ceres ≥ 2.1（镜像里是 1.14）。所以回环没有用它，等确认 |
| lightning-lm (gaoxiang12) | 不放进仓库，不集成进系统；只在对比评估时克隆固定 commit（`89d6347`）编译 | **无 LICENSE**（`package.xml` 里是 `TODO`，默认保留所有权利） | 不复制、不改写其代码。目前只在仓库外做过探查运行（[lightning_lm_notes.md](lightning_lm_notes.md)）；仓库和系统镜像里没有它的代码 |
| FAST_LIO_LOCALIZATION (HViktorTsoi) | 不放进仓库，不集成进系统；只在对比评估时克隆固定 commit（`2bc274e`） | GPL-2.0 | 只运行了它的两个脚本（改了一个视场角参数），见 [results/map_localization.md](results/map_localization.md) A2。没有复制它的代码 |
| rtk-slam-eval | 只在交叉验证时临时 clone，不放进仓库 | **无 LICENSE**（默认保留所有权利） | 不复制、不改写其代码 |
| RTK-SLAM 数据集 | 运行时下载到 `$STAR_DATA_ROOT` | CC BY 4.0 | 再分发片段时需要署名、注明改动 |
| TudoRun 数据集（RESPLE，ASIG-Lab） | 运行时下载到 `$STAR_DATA_ROOT`（`star fetch tudorun`，固定 revision） | **AGPL-3.0**（Hugging Face 卡片） | 不进仓库、不再分发；仓库里只有地址、大小和 sha256。AGPL 用在数据上的范围没有核实，要分发片段、转换后的 bag 或渲染的视频之前先确认。见 [datasets/tudorun/README.md](../datasets/tudorun/README.md) |
| M3DGR 数据集（sjtuyinjie） | 运行时下载到 `$STAR_DATA_ROOT`（`star fetch m3dgr`，固定 commit `5fc892c8` 和 sha256）；官方脚本 `ArUco_evaluate.py` 随 commit 克隆，不放进仓库 | MIT（仓库的 LICENSE） | 不进仓库、不再分发。MIT 是否也覆盖数据，上游没有写明，要分发片段、转换后的 bag 或渲染的视频之前先确认。见 [datasets/m3dgr/README.md](../datasets/m3dgr/README.md) |
| RESPLE 代码（ASIG-X） | **未引入** | GPL-3.0 | 只读了 README 和一个配置文件来核对外参，没有用也没有复制它的代码 |

## 与 Apache-2.0 的边界

- GPL-2.0 与 Apache-2.0 不兼容，不能合并成同一个作品。本仓库的处理方式如下：
  - 只以 submodule 指针的形式引用上游源码，在容器内编译成独立的程序
  - Python 工具（`star/`，Apache-2.0）只通过 ROS topic、bag 文件和磁盘文件与上游程序交互，不链接上游代码，不复制上游代码
  - `ros/star_slam` 链接了 BALM 的代码，整个目录按 GPL-2.0 授权（`package.xml` 里写明）；它和 `star/` 之间同样只通过 topic 和文件交互
- `patches/` 下针对 GPL 代码的补丁属于上游的衍生作品，按 **GPL-2.0** 授权。每个补丁文件头部写明这一点，`patches/LICENSE` 中也会说明。
- 构建出的 Docker 镜像包含 GPL 二进制，如果分发镜像，需要随附对应的源码（submodule commit + patches）。
