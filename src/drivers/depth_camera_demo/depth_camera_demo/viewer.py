"""Display color and depth images from standard ROS 2 image topics."""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class StreamViewer(Node):
    def __init__(self):
        super().__init__("depth_camera_stream_viewer")
        self.declare_parameter("rgb_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_rect_raw")
        self.declare_parameter("depth_max_m", 5.0)
        self.bridge = CvBridge()
        self.depth_max_m = float(self.get_parameter("depth_max_m").value)
        rgb_topic = self.get_parameter("rgb_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        self.create_subscription(Image, rgb_topic, self.on_rgb, 10)
        self.create_subscription(Image, depth_topic, self.on_depth, 10)
        self.get_logger().info(f"RGB: {rgb_topic} | depth: {depth_topic}")

    def on_rgb(self, message):
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except Exception as error:  # cv_bridge reports encoding and conversion errors here
            self.get_logger().warning(f"Could not decode RGB image: {error}")
            return
        cv2.imshow("RGB", image)
        cv2.waitKey(1)

    def on_depth(self, message):
        try:
            depth = self.bridge.imgmsg_to_cv2(message, desired_encoding="passthrough")
        except Exception as error:  # cv_bridge reports encoding and conversion errors here
            self.get_logger().warning(f"Could not decode depth image: {error}")
            return

        depth = np.asarray(depth)
        if depth.ndim == 3:
            depth = depth[:, :, 0]
        if depth.dtype == np.uint16:
            depth_m = depth.astype(np.float32) / 1000.0
        else:
            depth_m = depth.astype(np.float32)
        valid = np.isfinite(depth_m) & (depth_m > 0.0) & (depth_m <= self.depth_max_m)
        gray = np.zeros(depth_m.shape, dtype=np.uint8)
        gray[valid] = np.clip(255.0 * (1.0 - depth_m[valid] / self.depth_max_m), 0, 255).astype(np.uint8)
        color = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
        color[~valid] = 0
        cv2.imshow("Depth (near = warm)", color)
        cv2.waitKey(1)

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StreamViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
