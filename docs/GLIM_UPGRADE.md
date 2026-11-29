# GLIM 1.2.2 升级记录

本次升级日期：2026-11-01。源码以固定提交快照纳入仓库，版本清单为
`src/localization/GLIM/UPSTREAM_VERSIONS.json`。

| 组件 | 原声明版本 | 新版本 | 上游提交 |
|---|---|---|---|
| GLIM | 1.1.0 | 1.2.2 | `1a197c999e4865f5cab7c9cd25474128413ebbca` |
| glim_ros2 | 1.1.0 | 1.2.2 | `4d4ec524ccf1b02aa09b0af2af767ecc54343798` |

上游：https://github.com/koide3/glim 与 https://github.com/koide3/glim_ros2 。
旧源码没有独立 Git 历史，无法给出旧上游提交号。

## 构建与参数迁移

继续使用 Ubuntu 22.04、ROS 2 Humble、CPU Release，CUDA OFF、viewer ON。
系统库保持 GTSAM deb 4.3.0、gtsam_points 1.2.2、Iridescence 1.0.2。
本次移走旧 build/install 后完整构建，避免源码快照时间戳导致增量构建复用旧产物。
其他电脑从旧版本升级时，也应停止节点、备份并移走旧 build/install，再运行
`bash scripts/build.sh` 和 `bash scripts/verify.sh`。

本机 `config/local/glim_cpu` 已迁移：

- CPU odometry 使用 `ROBUST` 初始化，窗口 3 秒。
- 开启 `validate_imu`，关闭可选协方差计算 `compute_covs`。
- 将旧 `imu_bias_noise` 拆分为 `imu_bias_noise_acc=1e-5`、`imu_bias_noise_gyro=1e-6`。
  新版模型按时间间隔缩放，不能将旧值直接视为等价模型，运动数据仍需验证。
- 显式设置陀螺仪缩放 `ang_scale=1.0`，增加新版日志配置。
- 保留实机话题、坐标系、加速度缩放、外参和逐点时间设置。

首次启动需先积累初始化窗口内的有效点云及 IMU 数据。
旧配置若继续明确指定 `LOOSE`，不会自动启用 `ROBUST`。

## 本机备份与回退

备份位于仓库外：
`/home/dogtwin/BlockCatcher-backups/pre-glim-1.2.2-20261101/`。
包含旧源码目录、旧 build/install，以及源码、配置、脚本、文档和 install 的压缩快照
`source-config-install.tar.gz`。

回退时先运行 `bash scripts/start_tmux.sh stop`，将当前源码和 build/install 移到另一备份目录，
再从上述备份恢复旧源码、build/install，并从压缩快照恢复 `config/local`。
旧 install 应恢复到原工作区路径，完成后运行 `bash scripts/verify.sh`，
再运行 `bash scripts/start_tmux.sh --detach`。
不要在节点运行期间覆盖动态库。
