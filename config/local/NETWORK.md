# 本机雷达网络

- 当前雷达：Livox MID-360，IP `192.168.1.51`，MAC `58:b8:58:76:1f:e9`。
- 电脑网卡：`eno1`，当前雷达使用静态地址 `192.168.1.50/24`。保留 `192.168.10.50/24` 供旧配置使用。
- NetworkManager 配置：`BlockCatcher-Livox`，自动连接，不设置默认路由。
- 驱动配置：同目录下 `MID360_config.json`。

在仓库目录运行 `bash scripts/start_lidar.sh`，按 Ctrl+C 停止。
该网络配置已持久保存；Wi-Fi 保留为默认网络出口。

已验证当前雷达可通过 `eno1` 通信，并发布 PointCloud2 和 IMU 数据。驱动目标频率为约 10 Hz 和 200 Hz。
话题为 `/livox/lidar`、`/livox/imu`；实际消息帧分别为 `livox/lidar`、`livox_frame`。
此文件记录本机配置，其他电脑应使用自己的网卡和地址。
