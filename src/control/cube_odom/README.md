# Cube positions in GLIM odometry

`cube_odom` combines the D455/YOLO surface estimates from `/cube_seg/instances`
with GLIM's time-stamped TF. It publishes the results as JSON in
`std_msgs/msg/String` on `/cube_seg/instances_odom`.

## Connect the frames

The BlockCatcher GLIM configuration publishes `odom → livox_frame`. A rigidly
mounted D455 also needs its calibrated transform from `livox_frame` (or
another connected mounting frame) to the RGB optical frame reported by
`cube_seg`. The standalone D455 demo uses `d455_color_optical_frame`.

Publish the calibrated transform with your robot description, or use this
command with your measured translation in meters and quaternion in XYZW
order. The transform maps a point in the RGB optical frame into `livox_frame`.
Set the shell variables to the actual calibration before running the command.

```bash
ros2 run tf2_ros static_transform_publisher \
  --x "$CAMERA_X" --y "$CAMERA_Y" --z "$CAMERA_Z" \
  --qx "$CAMERA_QX" --qy "$CAMERA_QY" --qz "$CAMERA_QZ" --qw "$CAMERA_QW" \
  --frame-id livox_frame --child-frame-id d455_color_optical_frame
```

If another driver already publishes the camera's internal TF, attach its root
frame and let TF compose the optical transform. Use one TF parent per frame.
You can check connectivity with:

```bash
ros2 run tf2_ros tf2_echo odom d455_color_optical_frame
```

## Run

With GLIM, the calibrated TF, and the [RGB-D segmentation node](../../perception/cube_seg/README.md)
running, build and start the transformer from the workspace root:

```bash
./scripts/build.sh --packages-select cube_odom
source scripts/env.sh
ros2 run cube_odom transform_detections
```

Then read a report:

```bash
ros2 topic echo /cube_seg/instances_odom --once --full-length
```

The report keeps the detection timestamp and adds `source_frame_id`, the
target `frame_id`, and `transform_status`. For each transformed instance:

- `position_odom_m` is the estimated visible surface position in meters.
- `surface_normal_odom` is the dominant face direction, when available. This
  gives partial orientation. The cube center and rotation around the normal
  require additional information.

The original camera-relative estimates stay in `surface`. Use the new
`*_odom*` fields for odometry coordinates. The node waits up to `tf_wait_sec`
(default 2.0) for TF at the detection timestamp. Missing TF yields
`tf_unavailable` and null odom positions. Reports without a camera-space
position have status `no_3d_detections`. The latest TF is never substituted for
a missing historical transform. The default `odom_frame` is `odom`.

For a moving rig, camera and GLIM timestamps must share a clock. The standalone
D455 demo prefers a host-synchronized color capture timestamp when available
and logs when it falls back to frame receipt time. GLIM's odom origin is local
to the odometry run.
