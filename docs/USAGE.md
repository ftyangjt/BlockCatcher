# 使用教程

以下以单台 Livox MID-360、CPU 建图为例。先完成[环境安装与编译](INSTALL.md)。雷达 IP、安装外参和地图路径必须换成自己的数据。

## tmux 一键启动（已完成本地配置）

```bash
bash scripts/start_tmux.sh
```

首次使用需安装 `sudo apt-get install tmux python3-aiohttp`。脚本创建 `blockcatcher` 会话，`lidar` 窗口运行雷达驱动；收到 `/livox/lidar` 和 `/livox/imu` 实际消息后，`glim` 窗口启动 GLIM。等待数据超过 30 秒会报错，输出保留在窗口内。再次启动会复用已有会话，并为旧会话补上 `monitor` 网页窗口。

默认使用 `config/local/MID360_config.json` 和 `config/local/glim_cpu`。当前 GLIM 执行实时里程计和建图，未加载已有地图执行重定位。地图在正常退出后保存到 `data/dump_时间戳`，具体路径显示在 GLIM 窗口。

- `Ctrl+B` 后按 `W`：选择窗口。
- `Ctrl+B` 后按 `D`：离开会话，节点继续运行。
- `bash scripts/start_tmux.sh --detach`：直接后台启动。
- `bash scripts/start_tmux.sh attach`：重新进入会话。
- `bash scripts/start_tmux.sh stop`：先正常退出 GLIM 并等待保存，再停止雷达、关闭会话。若 45 秒仍未保存完毕，保留会话供检查。

GLIM 会在启动后静止初始化约 3 秒。若窗口显示进程已退出，先查看错误，再用 `stop` 关闭旧会话后重新启动。

## 远程实时位置页面

一键启动后，`monitor` 窗口自动运行网页服务，默认地址 `http://127.0.0.1:8080`。

在远程电脑的终端运行（主机名或 IP 替换为实际 SSH 地址；非默认 SSH 端口增加 `-p 端口`）：

```bash
ssh -N -L 8080:127.0.0.1:8080 dogtwin@192.168.5.100
```

保持该终端连接，在远程电脑浏览器打开 **http://localhost:8080**。如果本地 8080 已被占用，将命令左侧端口改为 `18080`，然后打开 `http://localhost:18080`。也可用 VS Code 远程窗口的“端口”面板转发远端 `8080`。

页面显示 D455 彩色画面、对齐深度、YOLO 分割、立方体相机和里程计坐标、可见面法向量，以及 GLIM 的 XYZ、姿态和 XY 轨迹。可切换 RGB 与分割画面。轨迹支持拖动、缩放、跟随、清空及导出 CSV，最多在当前浏览器页面保留 20,000 点。

轨迹优先使用 GLIM 的 `odom` 位姿，并在只有校正位姿时显示 `map` 坐标系。页面标注当前坐标系。立方体的 `odom` 坐标依赖 GLIM 和已标定的相机 TF，启动方法见[立方体里程计坐标](../src/control/cube_odom/README.md)。D455 和分割节点的启动方法见[立方体实例分割](../src/perception/cube_seg/README.md)。

单独启动网页：

```bash
bash scripts/start_monitor.sh
# 自定义端口：
bash scripts/start_monitor.sh --port 8081
```

服务默认只监听回环地址，SSH 转发即可远程访问。使用其他相机驱动时，可通过 `--rgb-topic` 和 `--depth-topic` 指定彩色图像与对齐深度的话题。网页提供只读监测。

## 1. 每个终端的准备

后续每个终端都先执行：

```bash
cd ~/workspaces/BlockCatcher
source scripts/env.sh
```

如果更换了克隆位置，请相应修改第一行路径。多终端或多电脑通信时，使用相同的 `ROS_DOMAIN_ID`，并确认没有意外开启 `ROS_LOCALHOST_ONLY=1`。

## 2. 创建独立的 CPU 配置

仓库原始 `config.json` 默认指向 GPU 模块，不能直接用于当前 CPU 构建。复制完整配置目录，再切换三个后端配置：

```bash
mkdir -p config/local
cp -r src/localization/GLIM/src/glim/config config/local/glim_cpu
cp src/drivers/livox_ros_driver2/src/config/MID360_config.json config/local/MID360_config.json
cp src/localization/static_tf_publish/config/static_tf.yaml config/local/static_tf.yaml

python3 - <<'PY'
from pathlib import Path
p = Path('config/local/glim_cpu/config.json')
s = p.read_text()
for module in ('odometry', 'sub_mapping', 'global_mapping'):
    s = s.replace(f'config_{module}_gpu.json', f'config_{module}_cpu.json')
p.write_text(s)
p = Path('config/local/glim_cpu/config_ros.json')
s = p.read_text().replace('"livo/imu"', '"livox_frame"')
s = s.replace('"acc_scale": 9.7949', '"acc_scale": 9.80665')
p.write_text(s)
PY
```

以上操作只在首次配置时执行。重新复制会覆盖自己的参数，后续直接编辑 `config/local` 中的文件。这些文件带注释，GLIM 使用的解析器支持注释，请勿直接交给标准 `json.load()` 解析。

检查以下配置：

| 文件 | 需要确认的内容 |
|---|---|
| `config/local/glim_cpu/config_ros.json` | 点云话题 `/livox/lidar`、IMU 话题 `/livox/imu`、雷达帧 `livox/lidar`、IMU 帧 `livox_frame`，以及加速度缩放 `acc_scale` |
| `config/local/glim_cpu/config_sensors.json` | 雷达与 IMU 的外参 `T_lidar_imu`、噪声参数、逐点时间设置 |
| `config/local/glim_cpu/config_preprocess.json` | 距离过滤、降采样等参数，按场景调整 |

`T_lidar_imu` 的数组顺序为平移和四元数 `[x,y,z,qx,qy,qz,qw]`。仓库参数来自原设备，应结合自己的硬件规格和标定结果确认。MID-360 原始加速度通常以 g 为单位，教程设 `acc_scale=9.80665`；若使用已转换为 m/s² 的其他驱动或录制数据，应设为 `1.0`。

## 3. 配置雷达网络

用网线连接雷达，为电脑对应的有线网卡设置与雷达相同网段的固定地址。推荐在 Ubuntu“设置 → 网络 → 有线 → IPv4 → 手动”中设置，避免误改其他接口。

仓库示例使用电脑 `192.168.1.50/24`、雷达 `192.168.1.3`。它们只是示例，雷达实际地址以自己的设备为准。检查网卡地址：

```bash
ip -br addr
```

编辑 `config/local/MID360_config.json`：

- `MID360.host_net_info` 中的 `cmd_data_ip`、`push_msg_ip`、`point_data_ip`、`imu_data_ip` 均填写电脑有线网卡 IP。
- `lidar_configs[0].ip` 填写雷达实际 IP。
- 通信端口先保留该型号的默认值；`log_data_ip` 无需启用时保持空字符串。

可用 `ping <雷达IP>` 辅助检查连通性；是否收到实际点云仍以 ROS 话题为准。若启用了防火墙，需要允许雷达与这些 UDP 端口通信。

## 4. 启动雷达驱动

完成本地 JSON 配置后，可在仓库目录执行 `bash scripts/start_lidar.sh` 启动驱动；也可用第一个参数指定其他配置文件。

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

已配置好本地 CPU 参数时，可直接执行 `bash scripts/start_glim.sh`。脚本默认使用 `config/local/glim_cpu`，每次正常退出保存到带时间戳的独立目录；第一个参数可指定配置目录，第二个参数可指定保存目录。

终端 B：

```bash
mkdir -p data
ros2 run glim_ros glim_rosnode --ros-args \
  -p config_path:="$PWD/config/local/glim_cpu" \
  -p dump_path:="$PWD/data/dump"
```

启动后先让雷达静止完成初始化，再开始移动。默认启用 GLIM 图形查看器，需要有效的桌面/OpenGL 环境。

若在无桌面的服务器运行，编辑 `config/local/glim_cpu/config_ros.json`，将 `extension_modules` 改成：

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

完成建图后，对 GLIM 终端按一次 Ctrl+C，等待优化和保存完成。`glim_rosnode` 会在正常退出时把地图 dump 写入 `dump_path`。不要直接强制杀死进程。dump 是 GLIM 地图目录，**不是一个 PLY 文件**。

查看保存结果：

```bash
ros2 run glim_ros offline_viewer "$PWD/data/dump" \
  --config_path "$PWD/config/local/glim_cpu"
```

也可以打开地图编辑器：

```bash
ros2 run glim_ros map_editor "$PWD/data/dump"
```

工具选项可通过 `--help` 查看。首次运行与退出后的保存行为需要在自己的图形/硬件环境确认。

## 6. 可选：发布雷达到底盘的静态 TF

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

准备已有的目标 PLY 点云文件，例如 `data/target.ply`。仓库没有提供通用目标地图，需自行采集或导出；GLIM dump 目录不能直接填到 `target_ply_path`。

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
  -p config_path:="$PWD/config/local/glim_cpu" \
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
