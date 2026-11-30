"""Show the RealSense D455's color and depth frames side by side."""

import argparse
from pathlib import Path
import sys

import cv2
import numpy as np
import pyrealsense2 as rs


WINDOW = "RealSense D455 | RGB and Depth"
WIDTH, HEIGHT, FPS = 640, 480, 30
D455_PRODUCT_ID = "0B5C"


def usb_d455_detected():
    for device in Path("/sys/bus/usb/devices").iterdir():
        try:
            if ((device / "idVendor").read_text().strip() == "8086"
                    and (device / "idProduct").read_text().strip().upper() == D455_PRODUCT_ID):
                return True
        except OSError:
            continue
    return False


def find_d455(context, serial):
    for device in context.query_devices():
        if device.get_info(rs.camera_info.product_id).upper() != D455_PRODUCT_ID:
            continue
        if serial is None or device.get_info(rs.camera_info.serial_number) == serial:
            return device
    if not usb_d455_detected():
        raise RuntimeError("Linux cannot see the D455. Reconnect it directly to a USB 3 port with a USB 3 data cable.")
    if serial is not None:
        raise RuntimeError(f"The SDK could not open D455 serial {serial}. Check the serial and USB permissions.")
    raise RuntimeError("Linux sees the D455, but the SDK could not open it. Check USB permissions and close other camera viewers.")


def wait_for_frames(pipeline):
    try:
        return pipeline.wait_for_frames(5000)
    except RuntimeError as error:
        if not usb_d455_detected():
            raise RuntimeError("The D455 disconnected during streaming. Reconnect it to USB 3 and rerun the viewer.") from error
        raise RuntimeError(f"No usable frame set from the D455 ({error}). Check the USB 3 cable and port.") from error


def label(image, text):
    cv2.rectangle(image, (0, 0), (image.shape[1], 36), (22, 22, 22), cv2.FILLED)
    cv2.putText(image, text, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 1, cv2.LINE_AA)


def depth_panel(depth_m, max_depth_m):
    valid = (depth_m > 0) & (depth_m <= max_depth_m)
    gray = np.zeros(depth_m.shape, dtype=np.uint8)
    gray[valid] = (255 * (1 - depth_m[valid] / max_depth_m)).astype(np.uint8)
    image = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
    image[~valid] = 0
    x, y = image.shape[1] // 2, image.shape[0] // 2
    distance = depth_m[y, x]
    reading = f"{distance:.2f} m" if distance > 0 else "unavailable"
    label(image, f"Depth | center {reading} | scale 0-{max_depth_m:g} m")
    cv2.drawMarker(image, (x, y), (255, 255, 255), cv2.MARKER_CROSS, 12)
    return image


def stream(args):
    context = rs.context()
    device = find_d455(context, args.serial)
    serial = device.get_info(rs.camera_info.serial_number)
    firmware = device.get_info(rs.camera_info.firmware_version)
    usb = device.get_info(rs.camera_info.usb_type_descriptor)
    print(f"RealSense D455 {serial} | firmware {firmware} | USB {usb}", flush=True)

    pipeline = rs.pipeline(context)
    config = rs.config()
    config.enable_device(serial)
    config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
    profile = pipeline.start(config)
    try:
        depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        print(f"Depth scale: {depth_scale * 1000:.3f} mm per unit", flush=True)
        if not args.probe:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            cv2.resizeWindow(WINDOW, 1100, 414)

        peak_valid = 0
        received = 0
        for _ in range(15):
            wait_for_frames(pipeline)
        while True:
            frames = wait_for_frames(pipeline)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                raise RuntimeError("Expected both color and depth in the same frame set")

            color = np.asanyarray(color_frame.get_data()).copy()
            depth_m = np.asanyarray(depth_frame.get_data()).astype(np.float32) * depth_scale
            if args.probe:
                peak_valid = max(peak_valid, int(np.count_nonzero(depth_m)))
                received += 1
                if received == 30:
                    print(f"Received {received} frame sets. RGB {color.shape[1]}x{color.shape[0]}, "
                          f"depth {depth_m.shape[1]}x{depth_m.shape[0]}, "
                          f"peak nonzero depth pixels: {peak_valid}")
                    if peak_valid == 0:
                        raise RuntimeError("No depth returns in the sampled scene")
                    return
                continue

            label(color, "RGB")
            cv2.imshow(WINDOW, np.hstack((color, depth_panel(depth_m, args.depth_max_m))))
            key = cv2.waitKey(1)
            if key in (27, ord("q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_AUTOSIZE) < 0:
                return
    finally:
        pipeline.stop()
        if not args.probe:
            cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", action="store_true", help="read 30 frame sets without a window")
    parser.add_argument("--serial", help="select a specific D455 by serial number")
    parser.add_argument("--depth-max-m", type=float, default=6.0,
                        help="upper limit of the depth color scale in meters (default 6)")
    args = parser.parse_args()
    if not np.isfinite(args.depth_max_m) or args.depth_max_m <= 0:
        parser.error("--depth-max-m must be positive and finite")
    try:
        stream(args)
    except KeyboardInterrupt:
        return 0
    except (RuntimeError, cv2.error) as error:
        print(f"D455 viewer: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
