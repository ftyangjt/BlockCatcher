# BlockCatcher

BlockCatcher 在 ROS 2 Humble 上使用 Livox MID-360 进行实时里程计和建图，
使用 Intel RealSense D455 检测立方体，并在浏览器中查看 RGB-D、检测结果和轨迹。
默认构建面向 Ubuntu 22.04 x86_64，使用 CPU。

## 仓库结构

| 目录 | 内容 |
| --- | --- |
| [`src/drivers/`](src/drivers/) | Livox 雷达驱动、SDK 和深度相机演示 |
| [`src/localization/`](src/localization/) | GLIM 里程计与建图 |
| [`src/perception/`](src/perception/) | 立方体分割、地图坐标转换与建塔区域状态跟踪 |
| [`monitor/`](monitor/) | 浏览器监测页面与服务端 |
| [`config/defaults/`](config/defaults/) | 版本控制中的默认配置 |
| [`scripts/`](scripts/) | 构建、环境设置与节点启动脚本 |
| [`docs/`](docs/) | 安装、网络配置与运行说明 |

`config/local/` 用于本机配置覆盖。`data/` 存放地图与诊断输出，
`build/`、`install/` 和 `log/` 由工作区构建生成。这些目录已由 Git 忽略。

## 安装与构建

安装 ROS、项目依赖和 Livox SDK 后，在仓库根目录构建工作区。[安装与验证](docs/INSTALL.md)

```bash
./scripts/build.sh
source scripts/env.sh
```

立方体分割还需要 OpenVINO。安装后，用同一个 Python 环境重新构建 `cube_seg`。
默认模型为 `nano640`，使用 640 × 640 的 INT8 YOLO26n-seg，模型文件共 3.8 MB。
原有 PyTorch 模型可通过 `model:=general` 或 `model:=specialist` 选择。
[分割依赖与模型选项](src/perception/cube_seg/README.md)

## 建图与浏览器监测

核对 MID-360 网络和 GLIM CPU 配置，连接 D455 并配置分割依赖后，启动雷达驱动、
GLIM、YOLO 检测与网页服务。检测画面在浏览器中查看，无需图形会话。
停止时使用 `./start.sh stop`，等待 GLIM 保存地图。
部署时可将 `config/defaults/` 里的配置复制到 `config/local/` 后调整，启动时优先使用本机副本。地图和诊断输出保存在 `data/`。
[雷达配置、建图与回放](docs/USAGE.md)

```bash
./start.sh
```

在运行 BlockCatcher 的电脑上打开 `http://127.0.0.1:8080`。远程访问时使用 SSH 转发。
[浏览器监测与远程访问](docs/USAGE.md#远程实时位置页面)

## 立方体检测

用仓库自带的图片验证分割和叠加图，无需相机或图形桌面。

```bash
./scripts/nodes/start_cube_seg_demo.sh image:=src/perception/cube_seg/demo/cubes.png output:=/tmp/cubes-overlay.png
```

如需单独使用桌面演示，先释放一键启动流程占用的 D455，再在图形会话中运行
`./scripts/nodes/start_cube_seg_demo.sh`。
分割节点发布掩膜、检测框和置信度。有对齐深度时，还会估算立方体可见面的相机坐标。
发布标定后的相机外参后，`cube_odom` 使用 GLIM 的校正位姿输出地图坐标。
[相机配置](src/drivers/depth_camera_demo/README.md) · [立方体地图坐标](src/perception/cube_odom/README.md)
