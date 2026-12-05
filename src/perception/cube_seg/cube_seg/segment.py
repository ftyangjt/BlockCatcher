"""Run cube instance segmentation on a ROS 2 color image topic."""

import json
from pathlib import Path
import sys
from time import perf_counter

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .depth_pose import estimate_surface
from .openvino_seg import OpenVinoSeg


DEFAULT_MODEL = "nano640"
MODELS = {
    "cobotsort": ("cobotsort_yolo11n.pt", 0.50),
    "nano640": ("nano640/best.xml", 0.35),
    "general": ("cube_seg_general/weights/cube_seg_general.pt", 0.35),
    "specialist": ("cube_seg_specialist/weights/cube_seg_specialist.pt", 0.40),
}
INPUT_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class CubeSeg(Node):
    def __init__(self):
        super().__init__("cube_seg")
        variant = self.declare_parameter("model", DEFAULT_MODEL).value
        if variant not in MODELS:
            raise ValueError(f"model must be one of: {', '.join(MODELS)}")
        model_path, default_confidence = MODELS[variant]
        weights = self.declare_parameter("weights", "").value
        if not weights:
            share = Path(get_package_share_directory("cube_seg"))
            weights = share / "release" / model_path
        weights = Path(weights).expanduser()
        if not weights.is_file():
            raise FileNotFoundError(f"Weights not found: {weights}")

        self.color_detection = variant == "cobotsort"
        self.openvino = weights.suffix.lower() == ".xml"
        self.confidence = self.declare_parameter("confidence", default_confidence).value
        self.image_size = self.declare_parameter("image_size", 0 if self.openvino else 640).value
        self.device = self.declare_parameter("device", "cpu").value
        cpu_threads = self.declare_parameter("cpu_threads", 4).value
        if not 0.0 <= self.confidence <= 1.0 or cpu_threads <= 0:
            raise ValueError("confidence must be in [0, 1] and cpu_threads must be positive")
        if self.openvino:
            self.model = OpenVinoSeg(weights, self.device, cpu_threads, self.image_size)
        else:
            if self.image_size <= 0:
                raise ValueError("image_size must be positive for PyTorch weights")
            import torch
            from ultralytics import YOLO

            if self.device == "cpu":
                torch.set_num_threads(cpu_threads)
            self.model = YOLO(str(weights), task="detect" if self.color_detection else "segment")
            if self.color_detection:
                self.color_classes = [index for index, name in self.model.names.items()
                                      if name in {"red_cube", "blue_cube"}]
        self.bridge = CvBridge()
        self.overlay = self.create_publisher(Image, "cube_seg/overlay", 1)
        self.instances = self.create_publisher(String, "cube_seg/instances", 1)
        depth_topic = self.declare_parameter("depth_topic", "").value
        camera_info_topic = self.declare_parameter("camera_info_topic", "camera_info").value
        self.camera_info = None
        if depth_topic:
            self.info_subscription = self.create_subscription(
                CameraInfo, camera_info_topic, self.on_camera_info, INPUT_QOS,
            )
            self.color_filter = Subscriber(self, Image, "image", qos_profile=INPUT_QOS)
            self.depth_filter = Subscriber(self, Image, depth_topic, qos_profile=INPUT_QOS)
            self.sync = ApproximateTimeSynchronizer(
                [self.color_filter, self.depth_filter], queue_size=4, slop=0.025,
            )
            self.sync.registerCallback(self.on_image)
            self.get_logger().info(f"Using registered depth from {depth_topic}")
        else:
            self.subscription = self.create_subscription(Image, "image", self.on_image, INPUT_QOS)
        self.get_logger().info(f"Loaded {weights.name} on {self.device} at confidence {self.confidence:g}")

    def on_camera_info(self, message):
        self.camera_info = message

    def registered_depth(self, color, depth):
        info = self.camera_info
        if (info is None or not color.header.frame_id or
                color.header.frame_id != depth.header.frame_id or
                color.header.frame_id != info.header.frame_id or
                (color.width, color.height) != (info.width, info.height) or
                (color.width, color.height) != (depth.width, depth.height) or
                not np.all(np.isfinite(info.k)) or min(info.k[0], info.k[4]) <= 0):
            self.get_logger().warning("Waiting for matching color calibration and aligned depth",
                                      throttle_duration_sec=5.0)
            return None
        if depth.encoding not in ("16UC1", "32FC1"):
            self.get_logger().warning(f"Unsupported depth encoding: {depth.encoding}",
                                      throttle_duration_sec=5.0)
            return None
        try:
            depth_m = self.bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
            return depth_m.astype(np.float32) * 0.001 if depth.encoding == "16UC1" else depth_m
        except CvBridgeError as error:
            self.get_logger().warning(f"Skipping depth image: {error}", throttle_duration_sec=5.0)
            return None

    def on_image(self, message, depth=None):
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().warning(f"Skipping color image: {error}", throttle_duration_sec=5.0)
            return

        start = perf_counter()
        if self.color_detection:
            result = self.model.predict(
                image, imgsz=self.image_size, conf=self.confidence, device=self.device,
                classes=self.color_classes, max_det=1, verbose=False,
            )[0]
        elif self.openvino:
            instances = self.model.predict(image, self.confidence)
        else:
            result = self.model.predict(image, imgsz=self.image_size, conf=self.confidence,
                                        device=self.device, retina_masks=True, verbose=False)[0]
        elapsed = (perf_counter() - start) * 1000
        if self.color_detection:
            instances = []
            for left, top, right, bottom, score, class_id in result.boxes.data.cpu().tolist():
                box = [left, top, right, bottom]
                polygon = np.array([[left, top], [right, top], [right, bottom], [left, bottom]])
                instances.append((box, score, None, polygon))
                cube_color = self.model.names[int(class_id)].split("_")[0]
        elif not self.openvino:
            instances = []
            if result.masks is not None:
                boxes = result.boxes.xyxy.cpu().tolist()
                scores = result.boxes.conf.cpu().tolist()
                masks = result.masks.data.cpu().numpy()
                instances = zip(boxes, scores, masks, result.masks.xy)
        overlay = image.copy() if self.openvino else result.plot()
        depth_m = self.registered_depth(message, depth) if depth is not None else None
        detections = []
        for box, score, mask, polygon in instances:
            left, top, right, bottom = box
            detection = {
                "confidence": round(score, 4),
                "bbox_xyxy": box,
                "center_xy": [(left + right) / 2, (top + bottom) / 2],
                "area_ratio": round(float(cv2.contourArea(polygon.astype(np.float32))) / (message.width * message.height), 5)
                if mask is None else round(float(np.count_nonzero(mask)) / mask.size, 5),
                "polygon_xy": polygon.tolist(),
            }
            if self.color_detection:
                detection["color"] = cube_color
            if depth is not None:
                surface = None
                if mask is not None and depth_m is not None and depth_m.shape == mask.shape:
                    try:
                        surface = estimate_surface(mask, depth_m, self.camera_info)
                    except (ValueError, ImportError, cv2.error) as error:
                        self.get_logger().warning(f"Cannot deproject mask: {error}",
                                                  throttle_duration_sec=5.0)
                detection["surface"] = surface
            detections.append(detection)
            if self.openvino:
                color = (0, 200, 0)
                cv2.polylines(overlay, [polygon.astype(np.int32)], True, color, 2, cv2.LINE_AA)
                cv2.rectangle(overlay, (int(left), int(top)), (int(right), int(bottom)), color, 1)
                cv2.putText(overlay, f"cube {score:.2f}", (int(left), max(52, int(top) - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)

        stamp = message.header.stamp
        report = {
            "stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec},
            "frame_id": message.header.frame_id,
            "width": message.width,
            "height": message.height,
            "count": len(detections),
            "inference_ms": round(elapsed, 1),
            "instances": detections,
        }
        if depth is not None:
            report["registered_depth"] = depth_m is not None
            if depth_m is not None:
                depth_stamp = depth.header.stamp
                report["depth_stamp"] = {"sec": depth_stamp.sec, "nanosec": depth_stamp.nanosec}
        self.instances.publish(String(data=json.dumps(report, separators=(",", ":"))))

        cv2.rectangle(overlay, (0, 0), (overlay.shape[1], 36), (25, 25, 25), cv2.FILLED)
        cv2.putText(overlay, f"Cubes: {len(detections)}   Inference: {elapsed:.0f} ms",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1, cv2.LINE_AA)
        for detection in detections:
            if depth is None or self.color_detection:
                break
            surface = detection["surface"]
            left, _, _, bottom = detection["bbox_xyxy"]
            label = "3D unavailable"
            if surface is not None:
                x, y, z = surface["position_camera_m"]
                label = f"XYZ {x:+.2f}, {y:+.2f}, {z:.2f} m"
            (label_w, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            anchor = (max(0, min(int(left), overlay.shape[1] - label_w)),
                      max(52, min(int(bottom) + 16, overlay.shape[0] - 5)))
            cv2.putText(overlay, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(overlay, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        output = self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
        output.header = message.header
        self.overlay.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CubeSeg()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ImportError, OSError, ValueError, RuntimeError) as error:
        print(f"cube_seg: {error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
