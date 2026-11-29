# 本机雷达网络

- 雷达：Livox MID-360，IP `192.168.10.17`，MAC `48:1c:b9:19:68:62`。
- 电脑网卡：`eno1`，静态地址 `192.168.10.50/24`。
- NetworkManager 配置：`BlockCatcher-Livox`，自动连接，不设置默认路由。
- 驱动配置：同目录下 `MID360_config.json`。

在仓库目录运行 `bash scripts/start_lidar.sh`，按 Ctrl+C 停止。
该网络配置已持久保存；Wi-Fi 保留为默认网络出口。

实机验证：12 秒收到 121 帧 PointCloud2 和 2402 条 IMU 消息，约为 10 Hz 和 200 Hz。
话题为 `/livox/lidar`、`/livox/imu`；实际消息帧分别为 `livox/lidar`、`livox_frame`。
此文件记录本机配置，其他电脑应使用自己的网卡和地址。
