# Depth camera RGB/depth demo

## Intel RealSense D455

From the workspace root, run `./scripts/archive/start_d455_camera.sh` to view RGB and
depth side by side at 640 × 480 and 30 fps. The cross shows the center depth
in meters. Black pixels have missing depth or fall outside the display scale.
The panels show images from the same SDK frame set in each camera's own pixel
coordinates. Press **Q** or **Esc** to close the window.

Use `--depth-max-m 8` to change the display scale, `--serial SERIAL` to pick a
specific D455, or `--probe` to verify 30 frame sets without opening a window.

On another Ubuntu PC, install OpenCV, NumPy, and the official
[RealSense Python SDK](https://github.com/realsenseai/librealsense/tree/master/wrappers/python)
in the same Python environment. The launcher defaults to `/usr/bin/python3`
and also checks the workspace's `.cache/d455-sdk` directory. Set `D455_PYTHON`
to use a different Python executable. Install the D455 udev rule as follows:

```bash
sudo install -m 0644 config/camera/70-blockcatcher-d455.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor=8086 --attr-match=idProduct=0b5c
udevadm settle
```

## Orbbec Astra Pro on this PC

From the BlockCatcher workspace root, run:

```bash
./scripts/archive/start_depth_camera.sh
```

The desktop window shows RGB and depth side by side. Aim the center cross at an
object to read its distance in millimeters. The depth colors cover 0–5 m and
missing or out-of-range pixels appear black. Press **Q** or **Esc** to exit.
The two views are independent, with no pixel registration or frame synchronization.

### Compare the depth filter

Close any live camera viewer, point the camera at a stationary scene, and run:

```bash
./scripts/archive/start_depth_camera.sh --compare-filters
```

The demo captures one sample per setting in sequence and displays both using the
same depth scale. Each panel reports the center reading, the count of valid pixels
through 5 m, and the count of pixels farther than 2.5 m on that scale. The demo
uses temporary driver configurations. Press **Q** or **Esc** to close it, then
rerun the command to sample another scene.

To check capture without opening a window:

```bash
./scripts/archive/start_depth_camera.sh --probe
```

This reads 30 frames from each interface and reports the frame sizes and valid
depth pixels. The RGB camera is selected by its stable V4L2 device link. Pass
`--rgb-device /dev/videoN` to override it.

### Setup on another Ubuntu x86-64 PC

Install `g++`, `pkg-config`, and `libopencv-dev` if they are missing.
Download the Linux [Orbbec OpenNI SDK](https://www.orbbec.com/developers/openni-sdk/),
extract the nested Linux x64 archive, and place its `sdk` directory at
`.cache/astra-openni/sdk` in the workspace. You can also set
`ORBBEC_OPENNI_SDK` to the absolute path of the extracted `sdk` directory.

Install the device-specific udev rule from the workspace root:

```bash
sudo install -m 0644 config/camera/70-blockcatcher-astra.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor=2bc5 --attr-match=idProduct=0403
udevadm settle
```

The rule grants access to the depth USB interface to the active local desktop
user. Reconnect the camera if the rule does not take effect immediately.

## ROS 2 topic viewer

This ROS 2 Humble package displays a camera driver's standard `sensor_msgs/Image` streams in two OpenCV windows. It works with a camera driver that publishes RGB and depth topics. The camera-specific driver still needs to be installed and launched separately.

Build from the workspace root:

```bash
source /opt/ros/humble/setup.bash
./scripts/build.sh
source scripts/env.sh
```

Start the camera's ROS 2 driver in one terminal. Check the published image topics:

```bash
ros2 topic list | grep image
```

Then run the viewer in a graphical desktop session:

```bash
ros2 run depth_camera_demo view_streams
```

Override topic names when the driver uses different names:

```bash
ros2 run depth_camera_demo view_streams --ros-args \
  -p rgb_topic:=/camera/rgb/image_raw \
  -p depth_topic:=/camera/depth/image_raw \
  -p depth_max_m:=5.0
```

The depth view accepts `16UC1` depth in millimeters and floating-point depth in meters. Invalid or out-of-range pixels appear black. A graphical desktop is required for the OpenCV windows.

## Camera setup

Driver installation and launch commands depend on the camera manufacturer and model. Use the manufacturer's ROS 2 driver to publish color and depth `sensor_msgs/Image` topics, then set `rgb_topic` and `depth_topic` to those names. Confirm the exact camera model before installing a device-specific SDK or driver.
