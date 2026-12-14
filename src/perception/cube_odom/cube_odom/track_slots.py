"""Track occupancy at configured map points or building spots using RGB-D reports."""

import json
from collections import OrderedDict
from itertools import product
from math import dist, isfinite
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import yaml

from .transform_detections import rotation_matrix, vector3


PLATFORM_TOLERANCE_M = 0.02
PLATFORM_SAMPLE_STEP_M = 0.05


def load_building_spots(path):
    try:
        config = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f"Cannot load building spots from {path}: {error}") from error
    if not isinstance(config, dict) or config.get("frame_id") != "map" or config.get("unit") != "meter":
        raise ValueError("Building spots must use frame_id: map and unit: meter")
    size = config.get("building_spot_size")
    verified = config.get("geometry_verified")
    spots = config.get("building_spots")
    if type(size) not in (int, float) or not isfinite(size) or size <= 0:
        raise ValueError("building_spot_size must be positive and finite")
    if type(verified) is not bool or not isinstance(spots, dict) or not spots:
        raise ValueError("Expected a boolean geometry_verified and a nonempty building_spots mapping")

    slots = []
    for name, spot in spots.items():
        if not isinstance(name, str) or not name.strip() or not isinstance(spot, dict):
            raise ValueError(f"Invalid building spot {name!r}")
        center = vector3(spot.get("position"))
        level, zone = spot.get("level"), spot.get("zone")
        if center is None or level not in ("L1", "L2") or zone not in ("red", "blue", "shared"):
            raise ValueError(f"Invalid position, level or zone for building spot {name}")
        slots.append({"id": name, "nominal_position_m": center.tolist(), "level": level, "zone": zone})
    return slots, {"building_spot_size": size, "geometry_verified": verified}


def project_pixels(points, info):
    matrix = np.asarray(info.k).reshape(3, 3)
    distortion = np.asarray(info.d)
    zero = np.zeros(3)
    if not np.any(distortion) or info.distortion_model in ("plumb_bob", "rational_polynomial"):
        pixels, _ = cv2.projectPoints(points, zero, zero, matrix, distortion)
    elif info.distortion_model == "equidistant":
        pixels, _ = cv2.fisheye.projectPoints(points[:, None], zero, zero, matrix, distortion)
    elif info.distortion_model == "realsense_inverse_brown_conrady":
        import pyrealsense2 as rs

        intrinsics = rs.intrinsics()
        intrinsics.width, intrinsics.height = info.width, info.height
        intrinsics.fx, intrinsics.fy = matrix[0, 0], matrix[1, 1]
        intrinsics.ppx, intrinsics.ppy = matrix[0, 2], matrix[1, 2]
        intrinsics.model = rs.distortion.inverse_brown_conrady
        intrinsics.coeffs = distortion.tolist()
        pixels = np.asarray([rs.rs2_project_point_to_pixel(intrinsics, point.tolist()) for point in points])
    else:
        raise ValueError(f"Unsupported camera distortion model: {info.distortion_model}")
    return pixels.reshape(-1, 2)


class CubeSlotTracker(Node):
    def __init__(self):
        super().__init__("cube_slot_tracker")
        building_spots_config = self.declare_parameter("building_spots_config", "").value
        self.tolerance = self.declare_parameter("match_tolerance_m", 0.10).value
        self.empty_frames = self.declare_parameter("empty_confirmation_frames", 3).value
        self.frame = self.declare_parameter("map_frame", "map").value
        if not isfinite(self.tolerance) or self.tolerance <= 0 or self.empty_frames < 1:
            raise ValueError("match_tolerance_m and empty_confirmation_frames must be positive")
        if not self.frame or self.frame.startswith("/"):
            raise ValueError("map_frame must be a nonempty TF frame without a leading slash")

        self.building_metadata = {}
        self.building_half_size = None
        if building_spots_config:
            if self.frame != "map":
                raise ValueError("Building spots require map_frame: map")
            self.slots, self.building_metadata = load_building_spots(building_spots_config)
            size = self.building_metadata["building_spot_size"]
            self.building_half_size = size / 2
            sample_count = int(np.ceil(size / PLATFORM_SAMPLE_STEP_M)) + 1
            offsets = np.linspace(-self.building_half_size, self.building_half_size, sample_count)
            self.platform_samples = np.array(list(product(offsets, offsets, (0.0,))))
        else:
            ids = self.declare_parameter("slot_ids", Parameter.Type.STRING_ARRAY).value
            positions = list(self.declare_parameter("slot_positions_map_m", Parameter.Type.DOUBLE_ARRAY).value)
            if not ids or any(not name.strip() for name in ids) or len(set(ids)) != len(ids):
                raise ValueError("slot_ids must contain unique, nonempty names")
            if len(positions) != 3 * len(ids) or not all(isfinite(value) for value in positions):
                raise ValueError("slot_positions_map_m must provide finite XYZ coordinates for each slot_id")
            self.slots = [
                {"id": name, "nominal_position_m": positions[3 * index:3 * index + 3]}
                for index, name in enumerate(ids)
            ]
            self.corners = np.array(list(product((-self.tolerance, self.tolerance), repeat=3)))

        for slot in self.slots:
            slot.update(present=None, position_map_m=None, surface_normal_map=None,
                        confidence=None, last_observed_stamp=None)
        self.empty_counts = [0] * len(self.slots)
        self.last_stamp = (0, 0)
        self.calibration = {}  # CameraInfo is valid until the driver publishes a new calibration.
        self.depth_frames = OrderedDict()
        self.bridge = CvBridge()
        self.output = self.create_publisher(
            String, "/cube_seg/slot_states", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(CameraInfo, "camera_info", self.on_camera_info, qos_profile_sensor_data)
        self.create_subscription(Image, "aligned_depth", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(String, "/cube_seg/instances_map", self.on_report, 10)
        self.publish(None)
        self.get_logger().info(f"Tracking {len(self.slots)} cube slots in {self.frame}")

    def on_camera_info(self, message):
        self.calibration[message.header.frame_id] = message

    def on_depth(self, message):
        stamp = message.header.stamp
        key = (message.header.frame_id, stamp.sec, stamp.nanosec)
        self.depth_frames[key] = message
        self.depth_frames.move_to_end(key)
        if len(self.depth_frames) > 96:  # Allow for TF wait and detector latency at 30 Hz.
            self.depth_frames.popitem(last=False)

    def depth_observation(self, report):
        pose = report.get("camera_pose_map")
        if report.get("registered_depth") is not True or not isinstance(pose, dict):
            return None
        source = report.get("source_frame_id")
        stamp = report.get("depth_stamp", report["stamp"])
        if not isinstance(stamp, dict) or not isinstance(source, str):
            return None
        sec, nanosec = stamp.get("sec"), stamp.get("nanosec")
        if type(sec) is not int or type(nanosec) is not int:
            return None
        message = self.depth_frames.pop((source, sec, nanosec), None)
        info = self.calibration.get(source)
        if message is None or info is None or message.encoding not in ("32FC1", "16UC1"):
            return None
        if (info.width, info.height) != (message.width, message.height):
            return None
        if not np.all(np.isfinite(info.k)) or not np.all(np.isfinite(info.d)) or min(info.k[0], info.k[4]) <= 0:
            return None
        position = vector3(pose.get("position_m"))
        rotation = pose.get("rotation_xyzw")
        if (position is None or not isinstance(rotation, list) or len(rotation) != 4
                or not all(type(value) in (int, float) and isfinite(value) for value in rotation)
                or not any(rotation)):
            return None
        quaternion = SimpleNamespace(**dict(zip("xyzw", rotation)))
        depth = self.bridge.imgmsg_to_cv2(message, desired_encoding="passthrough")
        if message.encoding == "16UC1":
            depth = depth.astype(np.float32) * 0.001
        return position, rotation_matrix(quaternion), info, depth

    def matching_slot(self, position):
        if self.building_half_size is None:
            distance, index = min((dist(position, slot["nominal_position_m"]), index)
                                  for index, slot in enumerate(self.slots))
            return (distance, index) if distance <= self.tolerance else None

        x, y, z = position
        half = self.building_half_size
        candidates = []
        for index, slot in enumerate(self.slots):
            cx, cy, cz = slot["nominal_position_m"]
            if (cx - half <= x <= cx + half and cy - half <= y <= cy + half
                    and z >= cz + PLATFORM_TOLERANCE_M):
                candidates.append((-cz, dist((x, y), (cx, cy)), index))
        if candidates:
            _, distance, index = min(candidates)
            return distance, index
        return None

    def is_clear(self, slot, observation, boxes):
        position, rotation, info, depth = observation
        center = slot["nominal_position_m"]
        building = self.building_half_size is not None
        if building and position[2] <= center[2] + PLATFORM_TOLERANCE_M:
            return False
        offsets = self.platform_samples if building else self.corners
        points = (center + offsets - position) @ rotation
        if np.any(points[:, 2] <= 0):
            return False
        pixels = project_pixels(points, info)
        if not np.all(np.isfinite(pixels)):
            return False
        minimum = pixels.min(axis=0)
        maximum = pixels.max(axis=0)
        if np.any(minimum < 0) or np.any(maximum > (info.width - 1, info.height - 1)):
            return False
        left, top = np.floor(minimum).astype(int)
        right, bottom = np.ceil(maximum).astype(int)
        if any(x0 <= right and x1 >= left and y0 <= bottom and y1 >= top for x0, y0, x1, y1 in boxes):
            return False
        if building:
            px, py = np.rint(pixels).astype(int).T
            measured = depth[py, px]
            # Compare each sample with its own expected depth on the platform.
            return bool(np.all(np.isfinite(measured) & (measured > 0)
                               & (np.abs(measured - points[:, 2]) <= PLATFORM_TOLERANCE_M)))
        region = depth[top:bottom + 1, left:right + 1]
        # The farthest corner plus a depth margin must lie in measured free space.
        return bool(region.size and np.all(np.isfinite(region) & (region > points[:, 2].max() + 0.01)))

    def on_report(self, message):
        try:
            report = json.loads(message.data)
            stamp = report["stamp"]
            sec, nanosec = stamp["sec"], stamp["nanosec"]
            instances = report["instances"]
            if (type(sec) is not int or sec < 0 or type(nanosec) is not int
                    or not 0 <= nanosec < 1_000_000_000 or not isinstance(instances, list)
                    or not all(isinstance(instance, dict) for instance in instances)):
                raise ValueError("invalid report stamp or instances")
        except (TypeError, ValueError, KeyError) as error:
            self.get_logger().warning(f"Invalid cube report: {error}", throttle_duration_sec=5.0)
            return
        if report.get("frame_id") != self.frame or (sec, nanosec) <= self.last_stamp:
            return
        self.last_stamp = (sec, nanosec)

        matches = {}
        if report.get("transform_status") == "transformed":
            for instance in instances:
                position = vector3(instance.get("position_map_m"))
                confidence = instance.get("confidence")
                if (position is None or type(confidence) not in (int, float) or not 0 <= confidence <= 1):
                    continue
                match = self.matching_slot(position)
                if match is None:
                    continue
                distance, index = match
                score = (confidence, -distance)
                if index not in matches or score > matches[index][0]:
                    matches[index] = (score, instance)

        boxes = []
        for instance in instances:
            box = instance.get("bbox_xyxy")
            if (not isinstance(box, list) or len(box) != 4
                    or not all(type(value) in (int, float) and isfinite(value) for value in box)):
                break
            boxes.append(box)
        observation = None
        try:
            if len(boxes) == len(instances) and len(matches) < len(self.slots):
                observation = self.depth_observation(report)
            clear = {
                index for index, slot in enumerate(self.slots)
                if index not in matches and observation is not None and self.is_clear(slot, observation, boxes)
            }
        except (CvBridgeError, cv2.error, ImportError, ValueError) as error:
            self.get_logger().warning(f"Cannot check slot visibility: {error}", throttle_duration_sec=5.0)
            clear = set()

        for index, slot in enumerate(self.slots):
            if index in matches:
                instance = matches[index][1]
                normal = vector3(instance.get("surface_normal_map"))
                slot.update(present=True, position_map_m=instance["position_map_m"],
                            surface_normal_map=normal.tolist() if normal is not None else None,
                            confidence=instance["confidence"], last_observed_stamp=stamp)
            self.empty_counts[index] = min(self.empty_counts[index] + 1, self.empty_frames) if index in clear else 0
            if self.empty_counts[index] == self.empty_frames:
                slot.update(present=False, position_map_m=None, surface_normal_map=None,
                            confidence=None, last_observed_stamp=stamp)
        self.publish(stamp)

    def publish(self, stamp):
        data = json.dumps({"frame_id": self.frame, "stamp": stamp, "slots": self.slots,
                           **self.building_metadata}, allow_nan=False)
        self.output.publish(String(data=data))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CubeSlotTracker()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, rclpy.exceptions.ParameterUninitializedException) as error:
        print(f"cube_slot_tracker: {error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
