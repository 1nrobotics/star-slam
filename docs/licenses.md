# 第三方许可证

| 组件 | 引入方式 | 许可证 | 备注 |
|---|---|---|---|
| star-slam（本仓库） | — | Apache-2.0 | |
| FAST_LIO (hku-mars) | submodule `third_party/FAST_LIO` | GPL-2.0 | 自带的 submodule ikd-Tree 也是 GPL-2.0；内置的 IKFoM_toolkit 使用 BSD-3 风格声明（HKU、Universität Bremen） |
| Voxel-SLAM (hku-mars) | submodule `third_party/Voxel-SLAM` | GPL-2.0（仓库根目录 LICENSE） | `package.xml` 中写的是 `TODO`；只编译其中的 `VoxelSLAM` 包 |
| GTSAM 4.0.3 (borglab) | 构建镜像时从源码编译，不放进仓库 | BSD | Voxel-SLAM 的依赖 |
| BALM (hku-mars) | 尚未引入 | GPL-2.0 | `package.xml` 中写的是 `TODO` |
| rtk-slam-eval | 只在交叉验证时临时 clone，不放进仓库 | **无 LICENSE**（默认保留所有权利） | 不复制、不改写其代码 |
| RTK-SLAM 数据集 | 运行时下载到 `$STAR_DATA_ROOT` | CC BY 4.0 | 再分发片段时需要署名、注明改动 |

## 与 Apache-2.0 的边界

- GPL-2.0 与 Apache-2.0 不兼容，不能合并成同一个作品。本仓库的处理方式如下：
  - 只以 submodule 指针的形式引用上游源码，在容器内编译成独立的程序
  - Python 工具只通过 ROS topic、bag 文件和磁盘文件与上游程序交互，不链接上游代码，不复制上游代码
- `patches/` 下针对 GPL 代码的补丁属于上游的衍生作品，按 **GPL-2.0** 授权。每个补丁文件头部写明这一点，`patches/LICENSE` 中也会说明。
- 构建出的 Docker 镜像包含 GPL 二进制，如果分发镜像，需要随附对应的源码（submodule commit + patches）。
