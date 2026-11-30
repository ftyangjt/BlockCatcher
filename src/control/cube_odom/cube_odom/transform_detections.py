"""Transform timestamped cube surfaces from camera coordinates into GLIM odom."""

from collections import deque
import json
from math import isfinite
import sys
from time import monotonic

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def vector3(value):
    if (isinstance(value, list) and len(value) == 3
            and all(type(item) in (int, float) and isfinite(item) for item in value)):
        return np.asarray(value, dtype=float)
    return None


def rotation_matrix(quaternion):
    x, y, z, w = np.asarray([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
    norm_squared = x*x + y*y + z*z + w*w
    return np.eye(3) + (2.0 / norm_squared) * np.array([
        [-y*y-z*z, x*y-z*w, x*z+y*w],
        [x*y+z*w, -x*x-z*z, y*z-x*w],
        [x*z-y*w, y*z+x*w, -x*x-y*y],
    ])


def surface_vector(instance, key):
    surface = instance.get("surface")
    return vector3(surface.get(key)) if isinstance(surface, dict) else None


class CubeOdom(Node):
    def __init__(self):
        super().__init__("cube_odom")
        self.target_frame = self.declare_parameter("odom_frame", "odom").value
        self.wait_sec = self.declare_parameter("tf_wait_sec", 2.0).value
        if not self.target_frame or self.target_frame.startswith("/"):
            raise ValueError("odom_frame must be a nonempty TF frame without a leading slash")
        if not isfinite(self.wait_sec) or self.wait_sec < 0:
            raise ValueError("tf_wait_sec must be finite and nonnegative")

        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.pending = deque(maxlen=32)
        self.output = self.create_publisher(String, "/cube_seg/instances_odom", 10)
        self.input = self.create_subscription(String, "/cube_seg/instances", self.on_report, 10)
        self.retry_timer = self.create_timer(0.05, self.process, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Transforming cube detections into {self.target_frame}")

    def on_report(self, message):
        try:
            report = json.loads(message.data)
            stamp = report["stamp"]
            sec, nanosec = stamp["sec"], stamp["nanosec"]
            if (type(sec) is not int or type(nanosec) is not int or sec < 0
                    or not 0 <= nanosec < 1_000_000_000 or sec == nanosec == 0):
                raise ValueError("the detection must have a valid nonzero timestamp")
            frame = report["frame_id"]
            if not isinstance(frame, str) or not frame or frame.startswith("/"):
                raise ValueError("invalid source frame")
            if not isinstance(report["instances"], list) or not all(
                isinstance(instance, dict) for instance in report["instances"]
            ):
                raise ValueError("instances must be a list of objects")
            time = Time(seconds=sec, nanoseconds=nanosec, clock_type=self.get_clock().clock_type)
            positions = [surface_vector(instance, "position_camera_m") for instance in report["instances"]]
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            self.get_logger().warning(f"Invalid cube report: {error}", throttle_duration_sec=5.0)
            return

        if len(self.pending) == self.pending.maxlen:
            self.get_logger().warning("Dropping oldest cube report while waiting for TF",
                                      throttle_duration_sec=5.0)
        self.pending.append((monotonic() + self.wait_sec, time, report, positions))
        self.process()

    def process(self):
        while self.pending:
            deadline, stamp, report, positions = self.pending[0]
            source_frame = report["frame_id"]
            transform = None
            status = "no_3d_detections"
            if any(position is not None for position in positions):
                try:
                    transform = self.buffer.lookup_transform(self.target_frame, source_frame, stamp)
                    status = "transformed"
                except TransformException as error:
                    if monotonic() < deadline:
                        return
                    status = "tf_unavailable"
                    self.get_logger().warning(
                        f"Missing TF {self.target_frame} <- {source_frame} at detection time: {error}",
                        throttle_duration_sec=5.0,
                    )
            self.pending.popleft()
            self.publish_report(report, positions, transform, status)

    def publish_report(self, report, positions, transform, status):
        report["source_frame_id"] = report["frame_id"]
        report["frame_id"] = self.target_frame
        report["transform_status"] = status
        if transform is not None:
            rotation = rotation_matrix(transform.transform.rotation)
            t = transform.transform.translation
            translation = np.array([t.x, t.y, t.z])
        for instance, position in zip(report["instances"], positions):
            instance["position_odom_m"] = None
            instance["surface_normal_odom"] = None
            if transform is None or position is None:
                continue
            instance["position_odom_m"] = (rotation @ position + translation).tolist()
            normal = surface_vector(instance, "surface_normal_camera")
            if normal is not None:
                instance["surface_normal_odom"] = (rotation @ normal).tolist()
        try:
            data = json.dumps(report, separators=(",", ":"), allow_nan=False)
        except ValueError as error:
            self.get_logger().warning(f"Invalid cube report values: {error}", throttle_duration_sec=5.0)
            return
        self.output.publish(String(data=data))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CubeOdom()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as error:
        print(f"cube_odom: {error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
