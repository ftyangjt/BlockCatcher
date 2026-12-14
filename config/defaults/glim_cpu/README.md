# MID-360 / GLIM CPU 基线配置

在仓库根目录运行 `./start.sh` 即可启动雷达与 GLIM。单独调试时，先在两个终端分别运行 `source scripts/env_wired.sh`，再分别运行 `bash scripts/nodes/start_lidar.sh` 和 `bash scripts/nodes/start_glim.sh`。
使用 CPU odometry/submapping/global mapping；仅加载 ROS 发布扩展，不依赖本地图形窗口。

- 输入 `/livox/lidar`（PointCloud2，约 10 Hz）和 `/livox/imu`（约 200 Hz）。
- IMU 消息实际 frame 为 `livox_frame`；点云 frame 为 `livox/lidar`。
- IMU 原始加速度为 g，`acc_scale=9.80665`。
- 点云 `timestamp` 为 FLOAT64 绝对纳秒：关闭自动判断，设置 absolute / 1e-9。
- `T_lidar_imu=[0.011,0.02329,-0.04412,0,0,0,1]`。
  参考 https://github.com/hku-mars/FAST_LIO/blob/main/config/mid360.yaml 中的 MID-360 外参，
  FAST-LIO 定义为 LiDAR 在 IMU 中的位姿，GLIM 定义相反，因此对平移取反（旋转为单位阵）。
  这是型号参考值，静止观测不能代替动态外参标定。
- `map -> odom -> livox_frame` 通过 `/tf` 随位姿更新。固定外参 `livox_frame -> livox/lidar` 通过 `/tf_static` 发布。

静止时 OVERLAP 关键帧策略可能不生成完整子地图，因此 `/glim_ros/map` 暂无消息属预期；
可以查看 `/glim_ros/points`、`/glim_ros/pose_corrected`、`/glim_ros/odom`。
按一次 Ctrl+C 正常退出 GLIM，会将剩余子地图、轨迹、图优化结果保存到启动时打印的目录。
历史静止观测结果见 [静止测试样例](../../../docs/examples/glim_stationary_results.json)。

2026-11-01 升级至 GLIM 1.2.2：使用 ROBUST 初始化（3 秒窗口），启用 IMU 验证；
偏置随机游走噪声拆分为 acc=1e-5、gyro=1e-6。新版噪声模型按时间间隔缩放，
与旧版单参数模型并非严格等价，动态运动仍需验证。[旧版 GLIM 迁移说明](../../../docs/INSTALL.md#从旧版-glim-迁移)
