# MID-360 有线网络配置示例

- 当前雷达：Livox MID-360，IP `192.168.1.51`，MAC `58:b8:58:76:1f:e9`。
- 电脑网卡：`eno1`，当前雷达使用静态地址 `192.168.1.50/24`。保留 `192.168.10.50/24` 供旧配置使用。
- NetworkManager 配置：`BlockCatcher-Livox`，自动连接，不设置默认路由。
- 驱动配置模板为 `config/defaults/MID360_config.json`。本机地址有变化时，复制到 `config/local/` 后修改。
- ROS 域为 `42`，默认将 ROS 通信限制在本机。雷达驱动继续通过 `eno1` 接收 MID-360 数据。
- Fast DDS 模板为 `config/defaults/fastdds-wired.xml`，定义回环地址、有线地址和共享内存。本机地址有变化时，同样使用 `config/local/` 副本。

在仓库根目录运行以下命令。已有 tmux 会话需要先用 `./start.sh stop` 正常退出，再启动以载入新环境。

```bash
./start.sh
```

单独运行雷达时，也先加载 `scripts/env_wired.sh`，再运行 `bash scripts/nodes/start_lidar.sh`。
在本机另开终端查看话题时，同样先加载有线环境，例如运行 `ros2 topic hz /livox/lidar`。
有线 NetworkManager 配置已持久保存，Wi-Fi 继续作为默认网络出口，可用于 SSH 和网页端口转发。

如果要在另一台电脑上直接运行 RViz，在雷达主机上用 `BLOCKCATCHER_ALLOW_REMOTE_ROS=1 ./start.sh` 启动。此时 Fast DDS 使用有线地址 `192.168.1.50` 和回环地址。将 RViz 电脑接到同一有线网段，给它分配空闲地址（如 `192.168.1.60/24`），并使用 ROS 域 `42`。启用客户端 Fast DDS 接口限制时，使用客户端自己的有线 IP。

已验证当前雷达可通过 `eno1` 通信，并发布 PointCloud2 和 IMU 数据。驱动目标频率为约 10 Hz 和 200 Hz。
话题为 `/livox/lidar`、`/livox/imu`；实际消息帧分别为 `livox/lidar`、`livox_frame`。
此文件记录本机配置，其他电脑应使用自己的网卡和地址。
