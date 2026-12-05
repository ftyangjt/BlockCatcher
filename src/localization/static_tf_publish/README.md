# static_tf_publish

从 YAML 发布静态坐标变换（TF），供 D455 安装外参和可选的雷达到底盘外参使用。

启用 `publish_base_odom_tf` 时会额外发布一条 `base_odom -> lidar_odom` 静态 TF，
该 TF 始终为配置中 `lidar_link -> base_link` 的逆变换，
用于让 `base_odom -> base_link` 表示底盘中心位姿。

一键启动通过 `scripts/nodes/start_d455_static_tf.sh` 读取 `config/defaults/d455_static_tf.yaml`，优先使用 `config/local/d455_static_tf.yaml`。

## 配置文件

默认配置文件：`src/localization/static_tf_publish/config/static_tf.yaml`

```yaml
static_tf:
  parent_frame: lidar_link
  child_frame: base_link
  x: 0.0
  y: 0.0
  z: 0.0
  roll: 0.0
  pitch: 0.0
  yaw: 0.0
  publish_base_odom_tf: true
  base_odom_frame: base_odom
  lidar_odom_frame: lidar_odom
```

## 字段说明

- x, y, z: 平移，单位 m
- roll, pitch, yaw: 旋转，单位 rad
- quaternion: 可选的四元数 `[qx, qy, qz, qw]`，存在时优先于欧拉角
- parent_frame: 父坐标系，默认 lidar_link
- child_frame: 子坐标系，默认 base_link
- publish_base_odom_tf: 是否发布 `base_odom -> lidar_odom`，默认 true
- base_odom_frame: 额外发布 TF 的父坐标系，默认 base_odom
- lidar_odom_frame: 额外发布 TF 的子坐标系，默认 lidar_odom

## 运行方式

```bash
ros2 launch static_tf_publish static_tf_publish.launch.py
```

指定其他配置文件：

```bash
ros2 launch static_tf_publish static_tf_publish.launch.py \
  config_file:=/absolute/path/to/static_tf.yaml
```
