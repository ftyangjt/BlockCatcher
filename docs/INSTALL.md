# 环境安装与编译

## 1. 支持的环境

本教程面向全新 **Ubuntu 22.04 LTS、x86_64/amd64、Bash** 环境，使用 ROS 2 Humble、GCC 11、CMake 3.22。建议至少 8 GB 内存，并为依赖和编译产物预留 15 GB 空间。

本教程不适用于直接在 Ubuntu 24.04、Windows 或 Jetson/ARM 上照抄执行。图形可视化需要可用的桌面和 OpenGL；远程无桌面使用方法见[使用教程](USAGE.md)。

以下 `sudo` 仅用于系统软件安装，**不要使用 sudo 编译工作区**。

## 2. 安装 ROS 2 Humble

首次安装按 ROS 2 官方的 Ubuntu 指南配置软件源并安装 Humble Desktop。
已有 `/opt/ros/humble/setup.bash` 时，可直接安装项目依赖。[ROS 2 Humble 的 Ubuntu 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep
source /opt/ros/humble/setup.bash
```

## 3. 安装系统开发依赖

```bash
sudo apt install -y \
  git curl gnupg ca-certificates build-essential cmake pkg-config ripgrep tmux \
  python3 python3-yaml python3-aiohttp python3-numpy python3-opencv python3-scipy python3-venv \
  libeigen3-dev libpcl-dev libboost-all-dev libfmt-dev libspdlog-dev \
  libopencv-dev libomp-dev libmetis-dev libglm-dev libglfw3-dev \
  libpng-dev libjpeg-dev libapr1-dev libopenmpi-dev \
  ros-humble-ament-cmake-auto ros-humble-ament-lint-auto \
  ros-humble-ament-lint-common ros-humble-rosidl-default-generators \
  ros-humble-rclcpp-components ros-humble-pcl-conversions \
  ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-image-transport-plugins ros-humble-message-filters ros-humble-tf2-ros \
  ros-humble-rosbag2 ros-humble-rosbag2-cpp ros-humble-rosbag2-compression
```

## 4. 安装 GLIM 的第三方库

GLIM 需要 GTSAM、gtsam_points 和 Iridescence。以下使用 GLIM 作者维护的 Ubuntu 22.04 PPA，选择与本仓库构建匹配的 CPU 版本。

```bash
curl -fsSL https://koide3.github.io/ppa/ubuntu2204/KEY.gpg \
  | gpg --dearmor --yes -o /tmp/blockcatcher-koide3.gpg
sudo install -m 0644 /tmp/blockcatcher-koide3.gpg /usr/share/keyrings/koide3-archive-keyring.gpg

echo 'deb [arch=amd64 signed-by=/usr/share/keyrings/koide3-archive-keyring.gpg] https://koide3.github.io/ppa/ubuntu2204 ./' \
  | sudo tee /etc/apt/sources.list.d/koide3.list > /dev/null
sudo apt update
sudo apt install -y \
  libgtsam-notbb-dev=4.3.0 \
  libgtsam-points-dev=1.2.2 \
  libiridescence-dev=1.0.2
sudo ldconfig
```

上述版本号是 deb 包版本；GTSAM 头文件内部可能显示 `4.3a1`。不要用 Ubuntu 中的其他 GTSAM 版本直接替代，也不要同时混装启用 TBB/CUDA 的变体。

若提示找不到版本，先执行 `apt-cache policy libgtsam-notbb-dev libgtsam-points-dev libiridescence-dev` 检查 PPA 是否更新成功。请先确认软件源配置及网络连接，再重试安装。

## 5. 获取源码

```bash
mkdir -p ~/workspaces
cd ~/workspaces
git clone https://github.com/ftyangjt/BlockCatcher.git
cd BlockCatcher
```

后续命令均在该仓库根目录执行。仓库路径可以自行选择，无需使用原开发者的用户名或目录。

确认源码完整：

```bash
source /opt/ros/humble/setup.bash
colcon list --base-paths src
```

当前源码包含 `cube_odom`、`cube_seg`、`depth_camera_demo`、`glim`、
`glim_ros`、`livox_ros_driver2` 和 `static_tf_publish` 共 7 个包。
Livox SDK2 在第 6 节单独安装。

## 6. 安装 Livox SDK 到系统

在仓库根目录执行：

```bash
cmake -S src/drivers/Livox-SDK2 -B /tmp/blockcatcher-livox-build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build /tmp/blockcatcher-livox-build --parallel 2
sudo cmake --install /tmp/blockcatcher-livox-build
sudo ldconfig
```

SDK 只在首次安装或更新源码后需要重装。工作区 `build.sh` 不再重复构建 SDK。

## 7. 编译与验证

```bash
./scripts/build.sh
source scripts/env.sh
(
  for package in cube_odom cube_seg depth_camera_demo glim glim_ros livox_ros_driver2 static_tf_publish; do
    ros2 pkg prefix "$package" || exit 1
  done
  ros2 launch static_tf_publish static_tf_publish.launch.py --show-args
)
```

构建脚本顺序编译工作区包。GLIM 使用 CPU Release 构建，开启查看器，默认每包最多两个编译任务。
新工作区应完成 7 个包的构建，上面的检查应列出每个包的安装路径。
若旧工作区仍缓存 `src/control/cube_odom`，可将 `build/cube_odom` 移到备份目录后重新构建。包名和 ROS 入口仍为 `cube_odom`。
`scripts/archive/verify.sh` 另外检查旧工作区中的 `small_gicp` 和 `glim2small_gicp`，适用于仍安装这两个包的工作区。

运行默认的 `nano640` 分割模型前，按分割包的步骤安装 OpenVINO，并用同一 Python 环境重新构建 `cube_seg`。可先用示例图片验证，无需相机。[分割依赖与构建](../src/perception/cube_seg/README.md#build-on-another-humble-pc)

新终端运行前需要加载工作区环境：

```bash
cd ~/workspaces/BlockCatcher
source scripts/env.sh
```

不必把加载命令写入 `.bashrc`；这样也便于与其他 ROS 工作区切换。

首次运行前，从 `config/defaults/` 核对设备模板，将需要调整的配置复制到 `config/local/` 后再编辑。[本机覆盖配置](USAGE.md#2-核对默认配置和本机覆盖)

内存不足时：

```bash
CMAKE_BUILD_PARALLEL_LEVEL=1 ./scripts/build.sh
```

## 8. 常见编译问题

| 现象 | 处理 |
|---|---|
| `source ... does not match ... used to generate cache` | 工作区曾被移动或拷贝了别人的构建产物。将 `build/install/log` 移到备份目录后重新编译；不要共享这些目录。 |
| `GTSAM`、`gtsam_points` 或 `Iridescence` 找不到 | 完成第 4 节，并使用 `./scripts/build.sh` 编译。 |
| `lib...so: cannot open shared object file` | 执行 `sudo ldconfig`，运行前执行 `source scripts/env.sh`。 |
| `Killed signal terminated program cc1plus` | 内存不足，改用单任务编译，关闭其他占用内存的程序。 |
| 缺少其他 ROS 依赖 | 核对第 3 节的安装结果，确认使用 Humble，而非其他 ROS 发行版。 |

若需要使用 `rosdep` 补充已声明的依赖，可执行：

```bash
# 仅首次初始化；若已存在该配置文件则无需再次初始化
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
```

`rosdep` 不能替代第 4 节：GLIM 的全部第三方依赖并未完整声明在 package.xml 中。

## 从旧版 GLIM 迁移

仓库固定使用 GLIM 和 glim_ros2 1.2.2。沿用旧配置时，请先停止节点并备份
配置与构建产物，再从干净的构建目录重编译。[上游版本清单](../src/localization/GLIM/UPSTREAM_VERSIONS.json)

- 当前 CPU 配置使用 `ROBUST` 初始化、3 秒窗口，并启用 `validate_imu`。
- 新版把 `imu_bias_noise` 拆分成 `imu_bias_noise_acc` 和 `imu_bias_noise_gyro`。仓库示例值为 `1e-5` 和 `1e-6`，噪声按时间间隔缩放，需用运动数据验证。
- 当前配置显式设置 `ang_scale=1.0`。迁移时核对 IMU 单位、话题、坐标系、外参与逐点时间设置。

完成安装后，按使用教程核对本地配置并启动。[使用教程](USAGE.md)
