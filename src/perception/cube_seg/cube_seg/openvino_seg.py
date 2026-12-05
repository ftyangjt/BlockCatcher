"""Decode the end-to-end YOLO cube segmentation models from the edge release."""

import cv2
import numpy as np


class OpenVinoSeg:
    def __init__(self, weights, device, cpu_threads, image_size):
        try:
            from openvino import Core
        except ImportError as error:
            raise ImportError("OpenVINO is required for .xml weights. See the cube_seg README.") from error

        binary = weights.with_suffix(".bin")
        if not binary.is_file():
            raise FileNotFoundError(f"OpenVINO weights not found: {binary}")

        core = Core()
        model = core.read_model(str(weights), str(binary))
        batch, channels, height, width = model.input().shape
        if (batch, channels) != (1, 3) or height != width:
            raise ValueError("Expected a fixed square OpenVINO input with shape [1, 3, size, size]")
        if image_size not in (0, height):
            raise ValueError(f"{weights.name} requires image_size={height}, got {image_size}")
        self.size = height

        # The export emits [x1, y1, x2, y2, score, class, mask coefficients].
        # Detections are already ranked by the model, so no extra NMS is needed.
        detections, prototypes = (
            next((port for port in model.outputs if len(port.shape) == rank), None)
            for rank in (3, 4)
        )
        if detections is None or prototypes is None or detections.shape[-1] != 6 + prototypes.shape[1]:
            raise ValueError("Expected end-to-end YOLO detections and mask prototypes")
        device = device.upper()
        config = {"INFERENCE_NUM_THREADS": cpu_threads} if device == "CPU" else {}
        self.compiled = core.compile_model(model, device, config)
        self.detections, self.prototypes = (
            next(port for port in self.compiled.outputs if len(port.shape) == rank)
            for rank in (3, 4)
        )

    def predict(self, image, confidence):
        height, width = image.shape[:2]
        scale = self.size / max(height, width)
        resized_w = max(1, round(width * scale))
        resized_h = max(1, round(height * scale))
        pad_x = (self.size - resized_w) // 2
        pad_y = (self.size - resized_h) // 2
        canvas = np.full((self.size, self.size, 3), 114, dtype=np.uint8)
        canvas[pad_y:pad_y + resized_h, pad_x:pad_x + resized_w] = cv2.resize(
            image, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR,
        )
        tensor = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
        tensor *= 1.0 / 255.0
        outputs = self.compiled([tensor])
        rows = outputs[self.detections][0]
        rows = rows[(rows[:, 4] >= confidence) & (rows[:, 4] > 0)]
        if not len(rows):
            return []

        prototypes = outputs[self.prototypes][0]
        channels, proto_h, proto_w = prototypes.shape
        logits = rows[:, 6:] @ prototypes.reshape(channels, -1)
        probabilities = (1.0 / (1.0 + np.exp(-np.clip(logits, -80, 80)))).reshape(-1, proto_h, proto_w)

        scale_x, scale_y = resized_w / width, resized_h / height
        proto_x, proto_y = proto_w / self.size, proto_h / self.size
        instances = []
        for row, probability in zip(rows, probabilities):
            box = (row[:4] - [pad_x, pad_y, pad_x, pad_y]) / [scale_x, scale_y, scale_x, scale_y]
            box = np.clip(box, 0, [width, height, width, height])
            left, top, right, bottom = np.ceil(box).astype(int)
            if right <= left or bottom <= top:
                continue

            # Sample only the box, mapping color pixel centers back through the
            # letterbox to the prototype grid. The mask stays aligned with depth.
            transform = np.array([
                [scale_x * proto_x, 0, ((left + 0.5) * scale_x + pad_x) * proto_x - 0.5],
                [0, scale_y * proto_y, ((top + 0.5) * scale_y + pad_y) * proto_y - 0.5],
            ])
            region = cv2.warpAffine(
                probability, transform, (right - left, bottom - top),
                flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE,
            )
            region = (region > 0.5).astype(np.uint8)
            contours, _ = cv2.findContours(region, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            polygon = max(contours, key=cv2.contourArea).reshape(-1, 2) + [left, top]
            mask = np.zeros((height, width), dtype=np.uint8)
            mask[top:bottom, left:right] = region
            instances.append((box.tolist(), float(row[4]), mask, polygon))
        return instances
