# 系统依赖与构建

当前依赖已安装到系统：GLIM 第三方 deb 由 apt/dpkg 管理；Livox SDK 安装在 `/usr/local`。
工作区不再需要 `.deps`。全部 6 个包已重新构建，并通过 `scripts/verify.sh`。

```bash
./scripts/build.sh
source scripts/env.sh
./scripts/verify.sh
```

`build.sh` 仅编译工作区包；SDK 源码保留在 `src/drivers/Livox-SDK2`，以便升级和重装。
每个新终端运行节点前加载 `env.sh`，系统动态库由 ldconfig 管理。
默认 CPU Release、开启可视化，最多两个编译任务；可设置 `CMAKE_BUILD_PARALLEL_LEVEL=1`。
完整安装与使用说明见 [安装教程](docs/INSTALL.md) 和 [使用教程](docs/USAGE.md)。
