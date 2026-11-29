# 环境安装与编译

## 1. 支持的环境

本教程面向全新 **Ubuntu 22.04 LTS、x86_64/amd64、Bash** 环境，使用 ROS 2 Humble、GCC 11、CMake 3.22。建议至少 8 GB 内存，并为依赖和编译产物预留 15 GB 空间。

本教程不适用于直接在 Ubuntu 24.04、Windows 或 Jetson/ARM 上照抄执行。图形可视化需要可用的桌面和 OpenGL；远程无桌面使用方法见[使用教程](USAGE.md)。

以下 `sudo` 仅用于系统软件安装，**不要使用 sudo 编译工作区**。

## 2. 安装 ROS 2 Humble

如果 `/opt/ros/humble/setup.bash` 已存在，可跳过 ROS 软件源配置，但仍需执行第 3 节安装项目依赖。

```bash
sudo apt update
sudo apt install -y locales software-properties-common curl gnupg ca-certificates
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository -y universe
sudo install -d -m 0755 /usr/share/keyrings
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /tmp/blockcatcher-ros.key
sudo install -m 0644 /tmp/blockcatcher-ros.key /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep
source /opt/ros/humble/setup.bash
```

如果网络无法访问上述地址，请换用可访问的 ROS 官方镜像；不要混入其他 Ubuntu 版本的软件源。

## 3. 安装系统开发依赖

```bash
sudo apt install -y \
  git build-essential cmake pkg-config python3 python3-yaml python3-aiohttp tmux \
  libeigen3-dev libpcl-dev libboost-all-dev libfmt-dev libspdlog-dev \
  libopencv-dev libomp-dev libmetis-dev libglm-dev libglfw3-dev \
  libpng-dev libjpeg-dev libapr1-dev libopenmpi-dev \
  ros-humble-ament-cmake-auto ros-humble-ament-lint-auto \
  ros-humble-ament-lint-common ros-humble-rosidl-default-generators \
  ros-humble-rclcpp-components ros-humble-pcl-conversions \
  ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-image-transport-plugins ros-humble-tf2-ros \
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
git clone --recurse-submodules https://github.com/ftyangjt/BlockCatcher.git
cd BlockCatcher
git submodule update --init --recursive
```

后续命令均在该仓库根目录执行。仓库路径可以自行选择，无需使用原开发者的用户名或目录。

确认源码完整：

```bash
source /opt/ros/humble/setup.bash
colcon list --base-paths src
```

应列出 `glim`、`glim_ros`、`livox_ros_driver2`、`small_gicp`、`glim2small_gicp`、`static_tf_publish` 共 6 个包。Livox SDK2 在第 6 节单独安装，不在此列表中。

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
./scripts/verify.sh
```

构建脚本顺序编译全部工作区包。GLIM 使用 `Release`、`BUILD_WITH_CUDA=OFF`、`BUILD_WITH_VIEWER=ON`，默认每包最多两个编译任务。

成功标志为 `Summary: 6 packages finished`。验证脚本检查 ROS 包发现、small_gicp 的 CMake 安装文件、安装产物的动态库依赖、可视化工具帮助入口，以及静态 TF 的 launch 参数解析。

GLIM 上游工具在 `--help` 时返回 1，输出中的 `Process exited with failure 1` 在此帮助检查中是预期行为；以整个 `verify.sh` 的退出码为准：

```bash
./scripts/verify.sh && echo '验证通过'
```

新终端运行前需要加载工作区环境：

```bash
cd ~/workspaces/BlockCatcher
source scripts/env.sh
```

不必把加载命令写入 `.bashrc`；这样也便于与其他 ROS 工作区切换。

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
| `ros2 pkg prefix small_gicp` 提示找不到 | small_gicp 是普通 CMake 库，不在 ament 包索引注册；使用 `verify.sh` 检查其安装文件。 |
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

接下来阅读[使用教程](USAGE.md)。
