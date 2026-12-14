# 使用教程

以下以单台 Livox MID-360、CPU 建图为例。先安装依赖并构建工作区，再核对雷达 IP、外参和地图路径。[环境安装与编译](INSTALL.md)

## tmux 一键启动（已完成本地配置）

先按下文核对 MID-360 网络和 GLIM CPU 配置。连接 D455，关闭其他占用相机的程序，
并准备 YOLO 的 OpenVINO 运行环境。[相机与分割依赖](../src/perception/cube_seg/README.md)

```bash
./start.sh
```

雷达通过 `eno1` 上的 `192.168.1.50/24` 通信。ROS 默认只在本机运行，使用域 `42`。[有线网络配置](NETWORK.md)

脚本创建 `blockcatcher` 会话，打开 `lidar`、`glim`、`static_tf`、`yolo` 和 `monitor` 窗口。
`static_tf` 窗口发布 `livox/lidar → d455_depth_optical_frame` 的安装名义值。
`yolo` 窗口中的 D455 节点打开相机后，从设备读取并发布 `d455_depth_optical_frame → d455_color_optical_frame` 的出厂外参。
`yolo` 窗口启动 D455 采集和 `nano640` 分割，结果可在网页查看。
收到 `/livox/lidar` 和 `/livox/imu` 消息后启动 GLIM。等待超过 30 秒时，可在
`glim` 窗口查看错误。再次执行启动命令会复用已有会话，并补齐缺少的
`static_tf`、`yolo` 和 `monitor` 窗口。D455 打开失败时可在 `yolo` 窗口查看错误。

MID-360 和 GLIM 使用下文的默认配置或对应的本机覆盖。当前 GLIM 执行实时里程计和建图，未加载已有地图执行重定位。地图在正常退出后保存到 `data/dump_时间戳`，具体路径显示在 GLIM 窗口。

- `Ctrl+B` 后按 `W`：选择窗口。
- `Ctrl+B` 后按 `D`：离开会话，节点继续运行。
- `./start.sh --detach`：直接后台启动。
- `./start.sh attach`：重新进入会话。
- `./start.sh stop`：先正常退出 GLIM 并等待保存，再停止雷达、静态 TF、YOLO 检测与网页服务。若 45 秒仍未保存完毕，保留会话供检查。

GLIM 会在启动后静止初始化约 3 秒。若窗口显示进程已退出，先查看错误，再用 `stop` 关闭旧会话后重新启动。

默认启动和网页使用 `config/defaults/building_spots.yaml`，有本机副本时优先使用 `config/local/building_spots.yaml`。点位节点在 `/cube_seg/slot_states` 发布 A–J 建塔区域的占用状态。
将 `BLOCKCATCHER_SLOTS_CONFIG` 指向自定义点位配置，可用固定点位模式启动新会话。
[点位配置与状态话题](../src/perception/cube_odom/README.md#建塔区域占用检测)

## 远程实时位置页面

一键启动后，`monitor` 窗口运行网页服务，默认地址 `http://127.0.0.1:8080`。

在远程电脑的终端运行（主机名或 IP 替换为实际 SSH 地址；非默认 SSH 端口增加 `-p 端口`）：

```bash
ssh -N -L 8080:127.0.0.1:8080 USER@ROBOT_HOST
```

保持该终端连接，在远程电脑浏览器打开 **http://localhost:8080**。如果本地 8080 已被占用，将命令左侧端口改为 `18080`，然后打开 `http://localhost:18080`。也可用 VS Code 远程窗口的“端口”面板转发远端 `8080`。

页面显示 D455 彩色画面、对齐深度、YOLO 分割、立方体相机和地图坐标、可见面法向量，以及 GLIM 的 XYZ、姿态和 XY 轨迹。可切换 RGB 与分割画面。轨迹支持拖动、缩放、跟随、清空及导出 CSV，最多在当前浏览器页面保留 20,000 点。

「建塔区域」按 `map` 坐标显示 L1、L2 和 A–J。状态来自 `/cube_seg/slot_states`，
点击区域可查看底面中心与实测方块表面的 XYZ。连续 30 秒无新确认时，该区域会标为「已过期」，
新会话中尚未确认的区域显示「待观测」。

轨迹优先显示 GLIM 的 `map` 校正位姿。网页从 `yolo` 窗口启动的节点获取 D455 图像和检测结果。
方块转换节点用相机外参和 `/glim_ros/pose_corrected` 输出立方体的 `map` 坐标。
[立方体地图坐标](../src/perception/cube_odom/README.md)

单独启动网页：

```bash
bash scripts/nodes/start_monitor.sh
# 自定义端口：
bash scripts/nodes/start_monitor.sh --port 8081
```

服务默认只监听回环地址，SSH 转发即可远程访问。使用其他相机驱动时，可通过 `--rgb-topic` 和 `--depth-topic` 指定彩色图像与对齐深度的话题。网页提供只读监测。

## 立方体分割

构建 `cube_seg` 并安装 OpenVINO 后，可以单独运行分割验证输入与输出。
桌面演示需要图形会话和空闲的 D455。第二条命令用仓库自带图片生成叠加图，适合无相机、无桌面的环境。

```bash
./scripts/nodes/start_cube_seg_demo.sh
./scripts/nodes/start_cube_seg_demo.sh image:=src/perception/cube_seg/demo/cubes.png output:=/tmp/cubes-overlay.png
```

默认模型使用 640 × 640 的 INT8 YOLO26n-seg。使用现有 ROS 相机驱动时，可把节点接入
彩色图、对齐深度和相机标定话题。[分割依赖、话题和模型选项](../src/perception/cube_seg/README.md)

## 1. 每个终端的准备

后续每个终端都先执行：

```bash
cd ~/workspaces/BlockCatcher
source scripts/env_wired.sh
source scripts/config.sh
```

如果更换了克隆位置，请相应修改第一行路径。其他网络环境可加载 `scripts/env.sh`，并为所有参与通信的节点设置相同的 `ROS_DOMAIN_ID`。

## 2. 核对默认配置和本机覆盖

`config/defaults/` 随源码提供 GLIM CPU 基线、MID-360 和 Fast DDS 模板、D455 安装名义外参以及建塔区域示例。启动脚本优先读取 `config/local/` 下同名的文件或目录。该目录由 Git 忽略，保存本机网络、外参与场地点位。

只复制需要修改的配置。GLIM 使用整目录覆盖，请复制完整的 `glim_cpu/` 后再编辑。

```bash
mkdir -p config/local
cp -an config/defaults/glim_cpu config/local/
cp -n config/defaults/d455_static_tf.yaml config/local/
cp -n config/defaults/building_spots.yaml config/local/
```

D455 安装位置标定后，更新 `config/local/d455_static_tf.yaml` 中的平移和四元数 `[qx, qy, qz, qw]`。单独启动相机静态 TF 时，可运行 `bash scripts/nodes/start_d455_static_tf.sh`，或在命令后传入配置文件路径。

GLIM 配置支持注释，编辑时应保留其格式。检查以下内容。

| 文件 | 需要确认的内容 |
|---|---|
| `config/defaults/glim_cpu/config.json` | 里程计、子地图和全局建图均使用 CPU 后端 |
| `config/defaults/glim_cpu/config_ros.json` | 点云话题 `/livox/lidar`、IMU 话题 `/livox/imu`、雷达帧 `livox/lidar`、IMU 帧 `livox_frame`，以及加速度缩放 `acc_scale` |
| `config/defaults/glim_cpu/config_sensors.json` | 雷达与 IMU 的外参 `T_lidar_imu`、噪声参数、逐点时间设置 |
| `config/defaults/glim_cpu/config_preprocess.json` | 距离过滤、降采样等参数，按场景调整 |

`T_lidar_imu` 的数组顺序为平移和四元数 `[x,y,z,qx,qy,qz,qw]`。仓库参数来自原设备，应结合自己的硬件规格和标定结果确认。MID-360 原始加速度通常以 g 为单位，教程设 `acc_scale=9.80665`；若使用已转换为 m/s² 的其他驱动或录制数据，应设为 `1.0`。

## 3. 配置雷达网络

用网线连接雷达，为电脑对应的有线网卡设置与雷达相同网段的固定地址。推荐在 Ubuntu“设置 → 网络 → 有线 → IPv4 → 手动”中设置，避免误改其他接口。

仓库的本机配置使用电脑 `192.168.1.50/24` 和雷达 `192.168.1.51`。
请使用自己设备的地址，并用以下命令检查网卡。

```bash
ip -br addr
```

复制模板，再编辑 `config/local/MID360_config.json`。

```bash
mkdir -p config/local
cp -n config/defaults/MID360_config.json config/local/
```

启用远程 ROS 且有线地址与示例不同时，将 `config/defaults/fastdds-wired.xml` 复制到 `config/local/` 并更新接口地址。雷达配置需核对以下字段。

- `MID360.host_net_info` 中的 `cmd_data_ip`、`push_msg_ip`、`point_data_ip`、`imu_data_ip` 均填写电脑有线网卡 IP。
- `lidar_configs[0].ip` 填写雷达实际 IP。
- 通信端口先保留该型号的默认值；`log_data_ip` 无需启用时保持空字符串。

可用 `ping <雷达IP>` 辅助检查连通性；是否收到实际点云仍以 ROS 话题为准。若启用了防火墙，需要允许雷达与这些 UDP 端口通信。

## 4. 启动雷达驱动

完成本地 JSON 配置后，可在仓库目录执行 `bash scripts/nodes/start_lidar.sh` 启动驱动；也可用第一个参数指定其他配置文件。

终端 A：

```bash
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p user_config_path:="$PWD/config/local/MID360_config.json" \
  -p xfer_format:=0 \
  -p multi_topic:=0 \
  -p publish_freq:=10.0 \
  -p frame_id:=livox/lidar
```

这里直接运行节点并显式传参，以使用自己的配置文件。`xfer_format=0` 输出 GLIM 所需的 `sensor_msgs/msg/PointCloud2`；不要换成只输出 Livox 自定义消息的模式。

终端 B 检查：

```bash
ros2 topic list
ros2 topic type /livox/lidar
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

点云类型应为 `sensor_msgs/msg/PointCloud2`，IMU 类型应为 `sensor_msgs/msg/Imu`。`hz` 命令持续运行，用 Ctrl+C 结束检查。若驱动持续输出但 CLI 统计不到频率，可用 `ros2 topic info /livox/lidar --verbose` 核对发布端与订阅端 QoS；Humble 的 `ros2 topic hz` 不提供 `--qos-reliability` 参数。

仓库也保留 `ros2 launch livox_ros_driver2 msg_MID360_launch.py` 等入口，但它们内嵌了原设备配置路径、消息格式及坐标系。直接使用前需核对对应 launch 文件；修改源码里的 launch 或 JSON 后需要重新构建才能更新安装副本。

## 5. 启动 GLIM 建图

已配置好本地 CPU 参数时，可直接执行 `bash scripts/nodes/start_glim.sh`。脚本会选用本机覆盖或 `config/defaults/glim_cpu`，每次正常退出保存到带时间戳的独立目录；第一个参数可指定配置目录，第二个参数可指定保存目录。

终端 B：

```bash
mkdir -p data
ros2 run glim_ros glim_rosnode --ros-args \
  -p config_path:="$(blockcatcher_config glim_cpu)" \
  -p dump_path:="$PWD/data/dump"
```

启动后先让雷达静止完成初始化，再开始移动。仓库的本地 CPU 配置只加载 ROS 发布扩展，可在无桌面的环境运行。

沿用其他配置在无桌面的服务器运行时，把 `extension_modules` 设为：

```json
"extension_modules": ["librviz_viewer.so"]
```

`librviz_viewer.so` 负责 ROS 点云、位姿和 TF 发布，保留它才能继续使用下面的 `/glim_ros/map` 和位姿话题。移除的是依赖本地窗口的 `libstandard_viewer.so` 和 `libmemory_monitor.so`。

终端 C 检查输出：

```bash
ros2 topic list | grep glim_ros
ros2 topic echo /glim_ros/pose_corrected --once
```

常用输出：

| 话题 | 内容 |
|---|---|
| `/glim_ros/map` | 全局地图点云，需等待子地图生成/更新 |
| `/glim_ros/points` | 当前帧点云 |
| `/glim_ros/odom` | 里程计 |
| `/glim_ros/pose_corrected` | 校正后的位姿，默认对应 IMU 参考系 |

可执行 `rviz2`，设置 Fixed Frame 为 `map`，添加 PointCloud2、TF、Odometry 等显示项。地图话题使用 transient-local QoS；看不到历史地图时检查 RViz 订阅的 Durability。

里程计诊断脚本把 CSV 和轨迹图写入 `data/glim_diagnostics/path/`，打点 YAML 写入 `data/glim_diagnostics/points/`。

完成建图后，对 GLIM 终端按一次 Ctrl+C，等待优化和保存完成。`glim_rosnode` 会在正常退出时把地图 dump 写入 `dump_path`。不要直接强制杀死进程。dump 是 GLIM 地图目录，**不是一个 PLY 文件**。

查看保存结果：

```bash
ros2 run glim_ros offline_viewer "$PWD/data/dump" \
  --config_path "$(blockcatcher_config glim_cpu)"
```

也可以打开地图编辑器：

```bash
ros2 run glim_ros map_editor "$PWD/data/dump"
```

工具选项可通过 `--help` 查看。首次运行与退出后的保存行为需要在自己的图形/硬件环境确认。

## 6. 可选：发布雷达到底盘的静态 TF

先复制包自带的底盘配置示例，再填写实际标定值。

```bash
mkdir -p config/local
cp -n src/localization/static_tf_publish/config/static_tf.yaml config/local/static_tf.yaml
```

仅建图可以先跳过本节。需要底盘坐标系时，编辑 `config/local/static_tf.yaml`，填入实际标定值，例如字段结构为：

```yaml
static_tf:
  parent_frame: livox/lidar
  child_frame: base_link
  x: 0.0
  y: 0.0
  z: 0.0
  roll: 0.0
  pitch: 0.0
  yaw: 0.0
  publish_base_odom_tf: false
  base_odom_frame: base_odom
  lidar_odom_frame: lidar_odom
```

上面的零值仅展示结构，请替换成实际外参。平移单位 m，欧拉角单位 rad。不要直接沿用仓库中原机器人 `0.26131/-0.22339/0.25399` 的安装位置。

```bash
ros2 launch static_tf_publish static_tf_publish.launch.py \
  config_file:="$PWD/config/local/static_tf.yaml"
```

这里关闭额外的 `base_odom -> lidar_odom` 静态变换，因为教程的 GLIM 使用 `map/odom/livox/imu/livox/lidar` 坐标系。若需要原项目的额外 TF，请先统一完整坐标树，避免同一 child frame 同时被多个节点发布。

发布静态 TF 不会自动把 `/glim_ros/pose_corrected` 或后续配准输出变成底盘中心位姿；下游仍需应用对应外参。

## 7. 可选：用已有 PLY 地图重定位

此流程需要工作区另行安装旧版配准包 `glim2small_gicp`。可先运行
`ros2 pkg prefix glim2small_gicp` 确认可用，再准备目标 PLY 点云文件，
例如 `data/target.ply`。使用 GLIM dump 时，先从查看器导出 PLY。

保持驱动和 GLIM 运行，在另一终端执行：

```bash
ros2 launch glim2small_gicp glim2small_gicp.launch.py \
  target_ply_path:="$PWD/data/target.ply" \
  source_map_topic:=/glim_ros/map \
  source_pose_topic:=/glim_ros/pose_corrected \
  target_frame_id:=target_map \
  max_correspondence_distance:=2.0 \
  verbose_topic_log:=true
```

该节点将 GLIM 地图与目标地图配准，再把输入位姿转换到目标地图坐标系。需要两份点云有足够重叠，并提供合理初值；这不是无初值全局地点识别。

初始位置差较大时，按实际地图关系填写参数：

```bash
ros2 launch glim2small_gicp glim2small_gicp.launch.py \
  target_ply_path:="$PWD/data/target.ply" \
  initial_guess_x:=1.0 initial_guess_y:=0.0 initial_guess_z:=0.0 \
  initial_guess_roll:=0.0 initial_guess_pitch:=0.0 initial_guess_yaw:=0.0
```

平移单位 m，角度单位 rad。示例 `1.0` 不是通用初值。`max_correspondence_distance` 应结合初始误差和场景调整，盲目放大会增加错误匹配风险。

查看输出：

```bash
ros2 topic echo /glim2small_gicp/robot_pose --once
ros2 topic echo /glim2small_gicp/robot_position --once
```

更多参数：

```bash
ros2 launch glim2small_gicp glim2small_gicp.launch.py --show-args
```

## 8. 可选：录制与回放

驱动运行时录制原始输入：

```bash
mkdir -p data
ros2 bag record -o data/livox_record /livox/lidar /livox/imu
```

结束录制按 Ctrl+C。回放时关闭实机驱动，避免同一话题同时有两路数据。先启动 GLIM：

```bash
ros2 run glim_ros glim_rosnode --ros-args \
  -p config_path:="$(blockcatcher_config glim_cpu)" \
  -p use_sim_time:=true \
  -p dump_path:="$PWD/data/replay_dump"
```

另一终端回放：

```bash
ros2 bag play data/livox_record --clock
```

参与回放的其他节点也应统一使用 `use_sim_time:=true`。不要让仿真时间与实时设备时间混用。

## 9. 排查顺序

1. 无雷达数据：核对网卡静态 IP、JSON 中全部主机 IP、雷达 IP 和 UDP 通信。
2. 有话题但 GLIM 不工作：确认点云为 PointCloud2、IMU 持续输出、话题名正确、逐点时间和加速度单位匹配。
3. 报 `libodometry_estimation_gpu.so` 缺失：检查传入的是第 2 节创建的 CPU 配置目录。
4. 报窗口或 OpenGL 错误：检查图形环境，或按第 5 节移除窗口扩展。
5. 地图话题暂未出现：等待 GLIM 生成子地图，并检查 `librviz_viewer.so` 是否保留。
6. 配准无结果：确认 PLY 路径、地图点数、两图重叠、初值以及源位姿话题。
7. 轨迹漂移或底盘位置不正确：复查时间、IMU 单位、外参和 TF；编译通过不能替代传感器标定。
