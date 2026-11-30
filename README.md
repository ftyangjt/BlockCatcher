# BlockCatcher

基于 ROS 2 Humble 的 Livox 雷达建图与地图定位工作区。

| 模块 | 作用 |
|---|---|
| Livox SDK2 / livox_ros_driver2 | 读取雷达点云与 IMU |
| GLIM / glim_ros | 激光惯性里程计、建图及可视化 |
| small_gicp | 点云配准库 |
| glim2small_gicp | 将 GLIM 地图配准到已有 PLY 地图，输出目标地图坐标系中的位姿 |
| static_tf_publish | 发布雷达到底盘的静态 TF |
| monitor | 浏览器实时 RGB-D、立方体坐标、GLIM 位姿、轨迹与 CSV 导出 |

建议环境：**Ubuntu 22.04 x86_64 + ROS 2 Humble**。默认构建为 CPU Release，开启可视化与 OpenCV，无需 CUDA。

- [环境安装与编译教程](docs/INSTALL.md)：新电脑从零安装，支持 sudo。
- [使用教程](docs/USAGE.md)：配置 MID-360、启动建图、保存地图、回放与重定位。
- [GLIM 升级记录](docs/GLIM_UPGRADE.md)：固定的上游版本、参数迁移与回退方法。
- [构建脚本说明](BUILD.md)：系统依赖、日常构建与验证方法。
- [深度相机](src/drivers/depth_camera_demo/README.md)：配置 RealSense D455 或 Astra Pro 并同时查看 RGB 与深度画面。
- [立方体实例分割](src/perception/cube_seg/README.md)：运行 ROS 2 分割节点，使用 D455 实时画面或本地图片测试模型。
- [立方体里程计坐标](src/control/cube_odom/README.md)：结合 GLIM 里程计与 D455 检测，输出 `odom` 坐标系下的位置和可见面的法向量。

依赖配置完成后，在仓库根目录执行：

```bash
./scripts/build.sh
source scripts/env.sh
./scripts/verify.sh
```

已在当前开发机验证 Livox SDK、全部 6 个工作区包的编译，以及动态库依赖和工具入口。教程中的实机步骤仍需结合各自雷达、网络和标定参数验证。

完成本地雷达与 GLIM 配置后，执行 `bash scripts/start_tmux.sh` 一键启动驱动、GLIM 和网页监测。
远程电脑执行 `ssh -N -L 8080:127.0.0.1:8080 用户名@雷达电脑地址`，然后浏览器打开 `http://localhost:8080`。
详细操作见[远程实时位置页面](docs/USAGE.md#远程实时位置页面)。

## 分享仓库前

请提交 `src/`、`scripts/`、`monitor/`、`docs/`、`README.md`、`BUILD.md` 和 `.gitignore`（排除 Python 的 `__pycache__` 缓存）。
不要提交 `build/`、`install/`、`log/`、`.deps/`、`.cache/`，也不要将个人地图、录制数据和设备配置当作构建依赖。

可使用 `git status --short` 和 `git ls-files src scripts docs` 检查源码和教程是否已纳入版本控制。仅上传教程而遗漏源码，其他人无法编译。
