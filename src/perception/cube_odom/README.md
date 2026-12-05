# Cube positions in the GLIM map

`cube_odom` combines the D455/YOLO surface estimates from `/cube_seg/instances`
with the IMU poses from `/glim_ros/pose_corrected`. It interpolates the corrected
pose at the image timestamp, composes it with the IMU-to-camera extrinsic, and
publishes the map-frame results as JSON in `std_msgs/msg/String` on
`/cube_seg/instances_map`.

## Connect the frames

GLIM and the D455 demo connect the following frames.

```text
odom → livox_frame → livox/lidar → d455_depth_optical_frame → d455_color_optical_frame
```

In `./start.sh`, the `static_tf` window runs
`scripts/nodes/start_d455_static_tf.sh`. Its nominal mount transform maps depth
optical coordinates into `livox/lidar` using XYZ `(0.038, 0.0475, -0.1115)`
meters and quaternion XYZW `(-0.5, 0.5, -0.5, 0.5)`. Replace these values with
measured LiDAR-to-depth extrinsics when available. For a standalone launch,
source `scripts/env_wired.sh` and run `bash scripts/nodes/start_d455_static_tf.sh`.

The D455 demo reads factory calibration when it opens the live camera and
publishes the depth-to-color TF. The aligned RGB-D data uses
`d455_color_optical_frame`. Check the mounting transform and the full chain
with these commands.

```bash
ros2 run tf2_ros tf2_echo livox/lidar d455_depth_optical_frame
ros2 run tf2_ros tf2_echo livox_frame d455_color_optical_frame
```

## Run

The live D455 launch starts the transformer automatically. For a standalone
[RGB-D segmentation node](../../perception/cube_seg/README.md), start the
transformer alongside GLIM and the calibrated TF:

```bash
./scripts/build.sh --packages-select cube_odom
source scripts/env_wired.sh
ros2 run cube_odom transform_detections
```

Then read a report:

```bash
ros2 topic echo /cube_seg/instances_map --once --full-length
```

The report keeps the detection timestamp and adds `source_frame_id`, the
target `frame_id`, and `transform_status`. For each transformed instance:

- `position_map_m` is the estimated visible surface position in meters.
- `surface_normal_map` is the dominant face direction, when available. This
  gives partial orientation. The cube center and rotation around the normal
  require additional information.

The original camera-relative estimates stay in `surface`. The node waits up
to `tf_wait_sec` (default 2.0) for the corrected pose and camera extrinsic at
the detection timestamp. Missing data yields `tf_unavailable` and null map
positions. Reports without a camera-space position have status
`no_3d_detections`. The default frames are `map` and `livox_frame`; customize
them with `map_frame` and `imu_frame`. Setting `pose_topic` to an empty string
selects the TF-based odom output on `/cube_seg/instances_odom`.

For a moving rig, camera and GLIM timestamps must share a clock. The standalone
D455 demo prefers a host-synchronized color capture timestamp when available
and logs when it falls back to frame receipt time. GLIM can update the map pose
as it optimizes the map.

## 建塔区域占用检测

从约定的场地起点按固定朝向启动，静止等待 GLIM 初始化。`./start.sh` 默认从
`config/local/building_spots.yaml`（存在时）或 `config/defaults/building_spots.yaml` 读取 A–J 的区域中心、尺寸、层级和归属。

```bash
./start.sh --detach
source scripts/env_wired.sh
ros2 topic echo /cube_seg/slot_states --qos-durability transient_local --full-length
```

方块可见表面点的 XY 落在区域边界内，且 Z 至少高出平台 0.02 m 时，该区域可判为占用。
确认空位需要连续帧中无重叠检测框，并且投影到区域底面的深度采样与平台预期深度一致。
建塔模式的输出包含 `building_spot_size` 和 `geometry_verified`，每个区域还包含 `level` 和 `zone`。
已有会话会复用 YOLO 窗口，修改区域配置后需重新启动会话。

GLIM 单独运行时，可在同一 ROS 环境中通过相机 launch 启用区域检测。

```bash
source scripts/config.sh
bash scripts/nodes/start_cube_seg_demo.sh headless:=true \
  building_spots_config:="$(blockcatcher_config building_spots.yaml)"
```

## 自定义固定点位

将平台放回标定点位时使用的起点和朝向，再启动 GLIM 并静止等待初始化。
一键启动会发布相机到 IMU 的静态 TF。可以先观察已知方块的 `position_map_m`，
再把相同参考点填入配置。该坐标对应可见表面，观察角度变化引起的测量偏差应计入匹配误差。

按[分割运行环境的构建方法](../../perception/cube_seg/README.md#build-on-another-humble-pc)
构建 `cube_seg` 和 `cube_odom`。

```bash
mkdir -p config/local
cp -n config/defaults/cube_slots.example.yaml config/local/cube_slots.yaml
```

修改 `config/local/cube_slots.yaml` 后，从工作区根目录启动一个新会话。
已有会话会复用正在运行的 YOLO 窗口，配置变更在重新启动后生效。

```bash
BLOCKCATCHER_SLOTS_CONFIG=config/local/cube_slots.yaml ./start.sh --detach
source scripts/env_wired.sh
ros2 topic echo /cube_seg/slot_states --qos-durability transient_local --full-length
```

如果 GLIM 已经单独运行，可以用
`./scripts/nodes/start_cube_seg_demo.sh headless:=true slots_config:=config/local/cube_slots.yaml`
启动 D455、YOLO、TF 转换和点位跟踪。启用跟踪的 launch 已包含 `transform_detections`。

- `slot_ids` 和 `slot_positions_map_m` 按相同顺序填写。每个 ID 对应三个以米为单位的 `map` 浮点坐标，点位数由 ID 列表长度决定。旧配置中的 `slot_positions_m` 需先转换或重新标定到 `map`，再写入新字段。
- `match_tolerance_m` 是实测表面坐标与最近固定点位之间允许的最大三维距离。同一帧内多个检测匹配同一点位时优先选置信度最高者。
- `confidence` 是 YOLO 分割节点的检测阈值。取值为 0 到 1。
- `empty_confirmation_frames` 是确认空位所需的连续帧数。每帧需要点位区域在画面内、已配准深度显示该区域为空闲空间，且区域内没有重叠检测框。

`/cube_seg/slot_states` 是 `std_msgs/msg/String` 类型的 JSON，包含 `frame_id`、
当前报告的采集时间 `stamp` 和完整 `slots` 数组。每项包含固定坐标和 `present`，
该字段为 `null`（未知）、`true`（有方块）或 `false`（已确认空位）。
有方块时还会记录最近的实测表面坐标、可用的法向量和置信度。
遮挡、超出视野、深度无效或 TF 缺失时，点位保留上次确认状态和 `last_observed_stamp`。
节点运行期间持续处理观测，使用 `./start.sh stop` 或向独立 launch 按 Ctrl+C 停止。
