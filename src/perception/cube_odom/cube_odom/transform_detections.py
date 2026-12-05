"""Transform timestamped cube surfaces using GLIM poses and camera extrinsics."""

from collections import deque
import json
from math import isfinite
import sys
from time import monotonic

from geometry_msgs.msg import Point, Pose, PoseStamped, TransformStamped, Vector3
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_pose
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
        self.pose_topic = self.declare_parameter("pose_topic", "/glim_ros/pose_corrected").value
        self.imu_frame = self.declare_parameter("imu_frame", "livox_frame").value
        map_frame = self.declare_parameter("map_frame", "map").value
        odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.target_frame = map_frame if self.pose_topic else odom_frame
        self.output_suffix = "map" if self.pose_topic else "odom"
        self.wait_sec = self.declare_parameter("tf_wait_sec", 2.0).value
        self.publish_camera_pose = self.declare_parameter("publish_camera_pose", False).value
        if any(not frame or frame.startswith("/") for frame in (self.target_frame, self.imu_frame)):
            raise ValueError("Target and IMU frames must be nonempty and have no leading slash")
        if self.pose_topic and self.target_frame == self.imu_frame:
            raise ValueError("map_frame and imu_frame must be different")
        if not isfinite(self.wait_sec) or self.wait_sec < 0:
            raise ValueError("tf_wait_sec must be finite and nonnegative")

        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        # Keep the corrected poses separate from the live odom TF chain.
        self.corrected_poses = Buffer() if self.pose_topic else None
        if self.pose_topic:
            self.pose_input = self.create_subscription(PoseStamped, self.pose_topic, self.on_pose, 20)
        self.pending = deque(maxlen=32)
        self.output = self.create_publisher(String, f"/cube_seg/instances_{self.output_suffix}", 10)
        self.input = self.create_subscription(String, "/cube_seg/instances", self.on_report, 10)
        self.retry_timer = self.create_timer(0.05, self.process, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Transforming cube detections into {self.target_frame} using {self.pose_topic or '/tf'}")

    def on_pose(self, message):
        stamp = message.header.stamp
        position, rotation = message.pose.position, message.pose.orientation
        norm_squared = sum(value * value for value in (rotation.x, rotation.y, rotation.z, rotation.w))
        if (message.header.frame_id != self.target_frame or stamp.sec < 0
                or not 0 <= stamp.nanosec < 1_000_000_000 or stamp.sec == stamp.nanosec == 0
                or not all(isfinite(value) for value in (position.x, position.y, position.z, norm_squared))
                or abs(norm_squared - 1.0) > 0.001):
            self.get_logger().warning(f"Invalid pose on {self.pose_topic}; expected a stamped {self.target_frame} pose",
                                      throttle_duration_sec=5.0)
            return
        sample = TransformStamped(header=message.header, child_frame_id=self.imu_frame)
        sample.transform.translation = Vector3(x=position.x, y=position.y, z=position.z)
        sample.transform.rotation = rotation
        self.corrected_poses.set_transform(sample, self.pose_topic)
        self.process()

    def lookup_camera_pose(self, source_frame, stamp):
        base_frame = self.imu_frame if self.pose_topic else self.target_frame
        extrinsic = self.buffer.lookup_transform(base_frame, source_frame, stamp)
        t = extrinsic.transform.translation
        pose = Pose(position=Point(x=t.x, y=t.y, z=t.z), orientation=extrinsic.transform.rotation)
        if self.corrected_poses is not None:
            corrected = self.corrected_poses.lookup_transform(self.target_frame, self.imu_frame, stamp)
            pose = do_transform_pose(pose, corrected)
        return pose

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
            camera_pose = None
            status = "no_3d_detections"
            has_positions = any(position is not None for position in positions)
            if has_positions or (self.publish_camera_pose and report.get("registered_depth") is True):
                try:
                    camera_pose = self.lookup_camera_pose(source_frame, stamp)
                    if has_positions:
                        status = "transformed"
                except TransformException as error:
                    if monotonic() < deadline:
                        return
                    if has_positions:
                        status = "tf_unavailable"
                    self.get_logger().warning(
                        f"Missing camera pose in {self.target_frame} at detection time: {error}",
                        throttle_duration_sec=5.0,
                    )
            self.pending.popleft()
            self.publish_report(report, positions, camera_pose, status)

    def publish_report(self, report, positions, camera_pose, status):
        report["source_frame_id"] = report["frame_id"]
        report["frame_id"] = self.target_frame
        report["transform_status"] = status
        pose_key = f"camera_pose_{self.output_suffix}"
        position_key = f"position_{self.output_suffix}_m"
        normal_key = f"surface_normal_{self.output_suffix}"
        if self.publish_camera_pose:
            report[pose_key] = None
        if camera_pose is not None:
            q = camera_pose.orientation
            rotation = rotation_matrix(q)
            t = camera_pose.position
            translation = np.array([t.x, t.y, t.z])
            if self.publish_camera_pose:
                report[pose_key] = {
                    "position_m": translation.tolist(),
                    "rotation_xyzw": [q.x, q.y, q.z, q.w],
                }
        for instance, position in zip(report["instances"], positions):
            instance[position_key] = None
            instance[normal_key] = None
            if camera_pose is None or position is None:
                continue
            instance[position_key] = (rotation @ position + translation).tolist()
            normal = surface_vector(instance, "surface_normal_camera")
            if normal is not None:
                instance[normal_key] = (rotation @ normal).tolist()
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
