# Cube segmentation on ROS 2 Humble

The default model is `nano640`, the 640 × 640 INT8 YOLO26n-seg model from
`cube_seg_edge_v1.1.zip`. Its bundled OpenVINO model files total 3.8 MB,
and its confidence threshold is 0.35. The PyTorch models from the
[original release](release/README.md) are available as `general` (0.35) and
`specialist` (0.40).

## Run the demo

Install the runtime and build the package first, including after a workspace
build that used system Python. [Build instructions](#build-on-another-humble-pc)

From the workspace root, close other viewers using the D455 and run this in a
graphical session.

```bash
./scripts/nodes/start_cube_seg_demo.sh
```

Place a red or blue cube in the D455's color view. The window shows the model's
masks, confidence scores, cube count, and CPU inference time. In live mode it
also shows each detected cube's estimated **X, Y, Z** in meters when enough
registered depth is available. Press **Q** or
**Esc** to close the demo. Try the same scene under different lighting or at
different distances with each model.

To publish live D455 frames and segmentation for the browser dashboard from
an SSH session, pass `headless:=true`. The workspace's tmux launcher uses
this mode.

```bash
./scripts/nodes/start_cube_seg_demo.sh headless:=true
```

For an image or a headless overlay export:

```bash
./scripts/nodes/start_cube_seg_demo.sh image:=src/perception/cube_seg/demo/cubes.png
./scripts/nodes/start_cube_seg_demo.sh model:=specialist image:=/absolute/path/to/cubes.jpg
./scripts/nodes/start_cube_seg_demo.sh image:=/absolute/path/to/cubes.jpg output:=/tmp/cubes-overlay.png
```

## Connect to a ROS camera

```bash
source scripts/env.sh
ros2 run cube_seg segment --ros-args -r image:=/camera/color/image_raw
```

The node accepts `sensor_msgs/msg/Image` on `image` with sensor-compatible
best-effort QoS. It publishes:

- `/cube_seg/overlay` as a BGR image with the original input header.
- `/cube_seg/instances` as a JSON object in `std_msgs/msg/String`. It contains
  the input stamp and frame ID, image size, cube count, inference time, and each
  instance's confidence, bounding box, center, mask area ratio, and polygon.
  Coordinates are pixels in the original color image. Bounding boxes use
  `[left, top, right, bottom]`. An image with no cubes yields an empty list.

Startup parameters are `model`, `weights`, `confidence`, `image_size`,
`device` (default `cpu`), and `cpu_threads` (default 4). Use `weights` to
load a local `.pt` checkpoint or an end-to-end YOLO OpenVINO `.xml` export
with a matching `.bin` file beside it. OpenVINO uses the export's fixed input
size by default (`image_size=0`). An explicit size must match the export.
PyTorch uses `image_size=640` by default.

## Camera-relative position and partial orientation

The live D455 demo enables RGB-D fusion automatically. For an existing RGB-D
driver, enable depth registration to color in the driver and then run:

```bash
ros2 run cube_seg segment --ros-args \
  -r image:=/camera/camera/color/image_raw \
  -p depth_topic:=/camera/camera/aligned_depth_to_color/image_raw \
  -p camera_info_topic:=/camera/camera/color/camera_info
```

Use your driver's topic names. Color and aligned depth are paired by their
timestamps within 25 ms. Both images and the calibration must share the color
optical frame and image size. Depth can be `16UC1` in millimeters or `32FC1`
in meters. Use calibration for the actual color image, including any distortion,
and publish it while the node is running. With `depth_topic` empty, the node
runs in RGB-only mode.

Read one report with `ros2 topic echo /cube_seg/instances --once --full-length`.
The report's `frame_id` identifies the coordinate frame. The demo uses
`d455_color_optical_frame`, where **X points right, Y down, and Z forward**.
Each instance has a `surface` object in RGB-D mode:

- `position_camera_m` is the median XYZ of the visible depth points within the
  segmentation mask. It measures the visible surface. The hidden cube center
  requires additional geometry, such as a known cube size and face association.
- `surface_normal_camera` is a unit vector pointing from a dominant visible face
  toward the camera, when a plane can be fitted confidently. It can change as
  a different face becomes dominant. Rotation about that normal is unresolved.
- `normal_inlier_fraction` reports the fraction of sampled points supporting
  the plane. `depth_pixel_count` counts the retained depth pixels before sampling.

An instance's `surface` is `null` when reliable depth is unavailable. A usable
position can still have a `null` normal. Image-only demo mode retains its 2D output.

## Build on another Humble PC

Create a Python 3.10 environment with access to system ROS packages using
`python3-venv`. NumPy stays below 2 for compatibility with Humble's `cv_bridge`.

```bash
/usr/bin/python3 -m venv --system-site-packages .cache/cube-seg-venv
.cache/cube-seg-venv/bin/python -m pip install 'numpy<2' 'opencv-python<4.12' 'openvino==2026.4.1'
source /opt/ros/humble/setup.bash
.cache/cube-seg-venv/bin/python /usr/bin/colcon build --base-paths src --packages-select cube_odom cube_seg
```

For an existing cube segmentation environment, install OpenVINO in that
environment and rerun the build command. If you use `general` or `specialist`,
install the optional CPU PyTorch dependencies in the same environment.

```bash
.cache/cube-seg-venv/bin/python -m pip install --extra-index-url https://download.pytorch.org/whl/cpu \
  'torch==2.4.1+cpu' 'torchvision==0.19.1+cpu'
.cache/cube-seg-venv/bin/python -m pip install 'numpy<2' 'opencv-python<4.12' 'ultralytics==8.4.66'
```

The D455 demo also needs RealSense USB access, `pyrealsense2`, and SciPy
(`python3-scipy`) to publish the factory depth-to-color transform. It uses the
existing BlockCatcher D455 SDK cache if present. Alternatively, install
`pyrealsense2` in the same environment. See the [D455 setup](../../drivers/depth_camera_demo/README.md).

The original archive contains checkpoints and model cards. To measure accuracy
in your environment, use independently labeled images with expected cube counts
and masks. The bundled two-cube image is synthetic and intended for checking
that the demo works without a camera.
