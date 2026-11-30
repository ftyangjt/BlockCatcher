"""Publish D455 RGB-D frames or a still image and show the ROS overlay."""

from pathlib import Path
import sys
from time import monotonic

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image


WINDOW = "Cube segmentation"


class Demo(Node):
    def __init__(self):
        super().__init__("cube_seg_demo")
        self.image_path = self.declare_parameter("image_path", "").value
        self.output_path = self.declare_parameter("output_path", "").value
        self.bridge = CvBridge()
        self.finished = False
        self.last_image_publish = float("-inf")
        self.received_overlay = False
        self.source = self.create_publisher(Image, "demo_image", 1)
        self.depth_source = self.create_publisher(Image, "demo_depth", 1)
        self.info_source = self.create_publisher(CameraInfo, "demo_camera_info", 1)
        self.overlay = self.create_subscription(Image, "cube_seg/overlay", self.show_overlay, 1)
        self.image = None
        if self.image_path:
            path = Path(self.image_path).expanduser()
            if not path.is_file():
                raise RuntimeError(f"Image not found: {path}")
            self.image = cv2.imread(str(path))
            if self.image is None:
                raise RuntimeError(f"Cannot read image: {path}")
        self.pipeline = None
        if not self.output_path:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            cv2.resizeWindow(WINDOW, 860, 645)
            canvas = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(canvas, "Waiting for segmentation...", (32, 245),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow(WINDOW, canvas)
        self.timer = self.create_timer(1 / 20, self.update)

    def start_camera(self):
        import pyrealsense2 as rs

        context = rs.context()
        device = next((device for device in context.query_devices()
                       if device.get_info(rs.camera_info.product_id).lower() == "0b5c"), None)
        if device is None:
            raise RuntimeError("D455 unavailable. Reconnect USB, or run the demo with image:=/path/to/image.jpg")
        pipeline = rs.pipeline(context)
        config = rs.config()
        config.enable_device(device.get_info(rs.camera_info.serial_number))
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        profile = pipeline.start(config)
        self.pipeline = pipeline
        self.align_to_color = rs.align(rs.stream.color)
        self.host_timestamp_domains = (rs.timestamp_domain.global_time, rs.timestamp_domain.system_time)
        intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        supported_distortions = {
            rs.distortion.none: "plumb_bob",
            rs.distortion.brown_conrady: "plumb_bob",
            rs.distortion.inverse_brown_conrady: "realsense_inverse_brown_conrady",
        }
        if intrinsics.model not in supported_distortions:
            raise RuntimeError(f"Unsupported D455 color calibration: {intrinsics.model}")
        fx, fy, cx, cy = intrinsics.fx, intrinsics.fy, intrinsics.ppx, intrinsics.ppy
        self.calibration = CameraInfo(
            width=intrinsics.width, height=intrinsics.height,
            distortion_model=supported_distortions[intrinsics.model],
            d=list(intrinsics.coeffs),
            k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
            r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        )
        self.last_frame_time = monotonic()
        self.get_logger().info("Streaming D455 RGB and registered depth")

    def capture_stamp(self, color, received):
        if self.get_clock().ros_time_is_active:
            return received.to_msg()
        if color.get_frame_timestamp_domain() in self.host_timestamp_domains:
            timestamp_ns = round(color.get_timestamp() * 1_000_000)
            if abs(received.nanoseconds - timestamp_ns) < 1_000_000_000:
                return Time(nanoseconds=timestamp_ns).to_msg()
        self.get_logger().warning("D455 capture time is not synchronized to the host; using frame receipt time",
                                  throttle_duration_sec=10.0)
        return received.to_msg()

    def update(self):
        if not self.output_path:
            key = cv2.waitKey(1)
            if key in (27, ord("q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_AUTOSIZE) < 0:
                self.finished = True
                return

        if self.source.get_subscription_count() == 0:
            return
        aligned_depth = None
        if self.image is not None:
            if self.received_overlay or monotonic() - self.last_image_publish < 1.0:
                return
            self.last_image_publish = monotonic()
            image = self.image
            frame = "cube_seg_demo_image"
            stamp = self.get_clock().now().to_msg()
        else:
            if self.pipeline is None:
                self.start_camera()
            frames = self.pipeline.poll_for_frames()
            received = self.get_clock().now()
            if frames:
                raw_color = frames.get_color_frame()
                frames = self.align_to_color.process(frames)
                color, aligned_depth = frames.get_color_frame(), frames.get_depth_frame()
            if not frames or not raw_color or not color or not aligned_depth:
                if monotonic() - self.last_frame_time > 5:
                    raise RuntimeError("No complete D455 RGB-D frames for 5 seconds. Check the USB connection.")
                return
            self.last_frame_time = monotonic()
            image = np.asanyarray(color.get_data())
            frame = "d455_color_optical_frame"
            stamp = self.capture_stamp(raw_color, received)

        message = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
        message.header.stamp = stamp
        message.header.frame_id = frame
        if aligned_depth:
            depth_m = np.asanyarray(aligned_depth.get_data()).astype(np.float32)
            depth_m *= aligned_depth.get_units()
            depth = self.bridge.cv2_to_imgmsg(depth_m, encoding="32FC1")
            depth.header = message.header
            self.calibration.header = message.header
            self.info_source.publish(self.calibration)
            self.depth_source.publish(depth)
        self.source.publish(message)

    def show_overlay(self, message):
        self.received_overlay = True
        overlay = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        if self.output_path:
            if not cv2.imwrite(str(Path(self.output_path).expanduser()), overlay):
                raise RuntimeError(f"Cannot save overlay: {self.output_path}")
            self.get_logger().info(f"Saved overlay to {self.output_path}")
            self.finished = True
        else:
            cv2.imshow(WINDOW, overlay)

    def close(self):
        try:
            if self.pipeline is not None:
                self.pipeline.stop()
        finally:
            if not self.output_path:
                cv2.destroyAllWindows()
            self.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Demo()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ImportError, RuntimeError, OSError, cv2.error) as error:
        print(f"cube_seg_demo: {error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.close()
        rclpy.try_shutdown()
    return 0
