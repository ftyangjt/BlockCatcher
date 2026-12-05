#!/usr/bin/env python3

import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def normalize_quaternion(qx: float, qy: float, qz: float, qw: float):
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    return qx / norm, qy / norm, qz / norm, qw / norm


def quaternion_rotate_vector(qx: float, qy: float, qz: float, qw: float, vx: float, vy: float, vz: float):
    # Rotate vector v by unit quaternion q using q * [v,0] * conj(q).
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)

    rx = vx + qw * tx + (qy * tz - qz * ty)
    ry = vy + qw * ty + (qz * tx - qx * tz)
    rz = vz + qw * tz + (qx * ty - qy * tx)
    return rx, ry, rz


def invert_transform(tx: float, ty: float, tz: float, qx: float, qy: float, qz: float, qw: float):
    # Inverse of [R, t] is [R^T, -R^T t].
    qx, qy, qz, qw = normalize_quaternion(qx, qy, qz, qw)
    iqx, iqy, iqz, iqw = -qx, -qy, -qz, qw
    itx, ity, itz = quaternion_rotate_vector(iqx, iqy, iqz, iqw, -tx, -ty, -tz)
    return itx, ity, itz, iqx, iqy, iqz, iqw


class StaticTfFromConfigNode(Node):
    def __init__(self):
        super().__init__("static_tf_from_config")
        self.declare_parameter("config_file", "")

        config_file = self.get_parameter("config_file").get_parameter_value().string_value
        if not config_file:
            raise RuntimeError("Parameter 'config_file' is empty.")

        config_path = Path(config_file)
        if not config_path.is_file():
            raise RuntimeError(f"Config file not found: {config_file}")

        with config_path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}

        tf_cfg = data.get("static_tf", data)

        parent_frame = str(tf_cfg.get("parent_frame", "lidar_link"))
        child_frame = str(tf_cfg.get("child_frame", "base_link"))
        x = float(tf_cfg.get("x", 0.0))
        y = float(tf_cfg.get("y", 0.0))
        z = float(tf_cfg.get("z", 0.0))
        publish_base_odom_tf = bool(tf_cfg.get("publish_base_odom_tf", True))
        base_odom_frame = str(tf_cfg.get("base_odom_frame", "base_odom"))
        lidar_odom_frame = str(tf_cfg.get("lidar_odom_frame", "lidar_odom"))

        if "quaternion" in tf_cfg:
            qx, qy, qz, qw = map(float, tf_cfg["quaternion"])
            norm = math.hypot(qx, qy, qz, qw)
            if not math.isfinite(norm) or norm <= 1e-12:
                raise ValueError("static_tf.quaternion must be finite and nonzero.")
            qx, qy, qz, qw = (value / norm for value in (qx, qy, qz, qw))
        else:
            roll = float(tf_cfg.get("roll", 0.0))
            pitch = float(tf_cfg.get("pitch", 0.0))
            yaw = float(tf_cfg.get("yaw", 0.0))
            qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)

        tf_msgs = []

        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = parent_frame
        tf_msg.child_frame_id = child_frame

        tf_msg.transform.translation.x = x
        tf_msg.transform.translation.y = y
        tf_msg.transform.translation.z = z

        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        tf_msgs.append(tf_msg)

        if publish_base_odom_tf:
            inv_x, inv_y, inv_z, inv_qx, inv_qy, inv_qz, inv_qw = invert_transform(x, y, z, qx, qy, qz, qw)

            odom_tf_msg = TransformStamped()
            odom_tf_msg.header.stamp = tf_msg.header.stamp
            odom_tf_msg.header.frame_id = base_odom_frame
            odom_tf_msg.child_frame_id = lidar_odom_frame
            odom_tf_msg.transform.translation.x = inv_x
            odom_tf_msg.transform.translation.y = inv_y
            odom_tf_msg.transform.translation.z = inv_z
            odom_tf_msg.transform.rotation.x = inv_qx
            odom_tf_msg.transform.rotation.y = inv_qy
            odom_tf_msg.transform.rotation.z = inv_qz
            odom_tf_msg.transform.rotation.w = inv_qw
            tf_msgs.append(odom_tf_msg)

        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.static_broadcaster.sendTransform(tf_msgs)

        self.get_logger().info(
            "Published static TF from config: "
            f"{parent_frame} -> {child_frame}, "
            f"xyz=({x:.4f}, {y:.4f}, {z:.4f}), "
            f"xyzw=({qx:.4f}, {qy:.4f}, {qz:.4f}, {qw:.4f})"
        )
        if publish_base_odom_tf:
            self.get_logger().info(
                f"Published static TF from inverse({parent_frame} -> {child_frame}): "
                f"{base_odom_frame} -> {lidar_odom_frame}, "
                f"xyz=({inv_x:.4f}, {inv_y:.4f}, {inv_z:.4f})"
            )


def main():
    rclpy.init()
    node = StaticTfFromConfigNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
