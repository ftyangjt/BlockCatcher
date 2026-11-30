#!/usr/bin/env python3
"""ROS 2 position stream and local web dashboard."""
import argparse
import asyncio
from collections import deque
import json
import math
from pathlib import Path
import time
import uuid

from aiohttp import web


STREAMS = ('rgb', 'depth', 'overlay')
REPORT_FIELDS = ('confidence', 'bbox_xyxy', 'area_ratio',
                 'position_odom_m', 'surface_normal_odom')
SURFACE_FIELDS = ('position_camera_m', 'surface_normal_camera',
                  'normal_inlier_fraction', 'depth_pixel_count')


class State:
    def __init__(self, depth_max_m=6.0):
        self.started = time.monotonic()
        self.run_id = str(uuid.uuid4())
        keys = ('lidar', 'imu', 'pose', 'odom_pose', 'camera_cubes', 'odom_cubes', *STREAMS)
        self.events = {key: deque(maxlen=2500) for key in keys}
        self.last = {}
        self.pose = None
        self.odom_pose = None
        self.seq = 0
        self.odom_seq = 0
        self.reports = {}
        self.images = {}
        self.depth_max_m = depth_max_m

    def observe(self, key, now=None):
        now = time.monotonic() if now is None else now
        self.events[key].append(now)
        self.last[key] = now

    def position(self, msg, key='pose'):
        value = msg.pose.pose if key == 'odom_pose' else msg.pose
        p, q = value.position, value.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        norm = math.sqrt(sum(v*v for v in values[3:]))
        if not all(math.isfinite(v) for v in values) or norm < 1e-6:
            return
        x, y, z, w = (v / norm for v in values[3:])
        self.observe(key)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = dict(x=p.x, y=p.y, z=p.z,
                    roll=math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))),
                    pitch=math.degrees(math.asin(max(-1, min(1, 2*(w*y-z*x))))),
                    yaw=math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))),
                    stamp=stamp, frame=msg.header.frame_id)
        if key == 'odom_pose':
            self.odom_pose = pose
            self.odom_seq += 1
        else:
            self.pose = pose
            self.seq += 1

    def detections(self, key, payload):
        try:
            report = json.loads(payload)
            details = []
            for instance in report['instances']:
                item = {field: instance.get(field) for field in REPORT_FIELDS}
                surface = instance.get('surface')
                item['surface'] = {field: surface.get(field) for field in SURFACE_FIELDS} if surface else None
                details.append(item)
            result = {field: report.get(field) for field in (
                'stamp', 'frame_id', 'source_frame_id', 'inference_ms', 'registered_depth', 'transform_status',
            )}
            result['instances'] = details
            json.dumps(result, allow_nan=False)
        except (ValueError, TypeError, KeyError, AttributeError):
            return
        self.reports[key] = result
        self.observe(key)

    def image(self, key, jpeg, width, height):
        seq = self.images[key][1]['seq'] + 1 if key in self.images else 1
        self.images[key] = (jpeg, dict(seq=seq, width=width, height=height))
        self.observe(key)

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        status = {}
        for key, events in self.events.items():
            recent = [t for t in events if t >= now-5]
            age = max(0, now-self.last[key]) if key in self.last else None
            rate = (len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 and recent[-1]>recent[0] else 0
            status[key] = dict(hz=rate, age_s=age, online=age is not None and age < 2)
        return dict(run_id=self.run_id, seq=self.seq, uptime_s=now-self.started,
                    pose=self.pose, odom_pose=self.odom_pose, odom_seq=self.odom_seq, status=status,
                    images={key: item[1] for key, item in self.images.items()}, reports=dict(self.reports),
                    depth_max_m=self.depth_max_m,
                    stamp_age_s=time.time()-self.pose['stamp'] if self.pose else None)


def create_app(state):
    app = web.Application()
    async def index(request):
        return web.FileResponse(Path(__file__).with_name('index.html'))
    async def snapshot(request):
        return web.json_response(state.snapshot())
    async def asset(request):
        return web.FileResponse(Path(__file__).with_name(request.match_info['name']))
    async def image(request):
        item = state.images.get(request.match_info['stream'])
        if item is None:
            raise web.HTTPNotFound()
        return web.Response(body=item[0], content_type='image/jpeg', headers={'Cache-Control': 'no-store'})
    async def stream(request):
        ws = web.WebSocketResponse(heartbeat=15)
        await ws.prepare(request)
        async def send():
            while not ws.closed:
                await ws.send_json(state.snapshot())
                await asyncio.sleep(.1)
        task = asyncio.create_task(send())
        try:
            async for _ in ws:
                pass
        finally:
            task.cancel()
            try:
                await task
            except (asyncio.CancelledError, ConnectionError):
                pass
        return ws
    app.router.add_get('/', index)
    app.router.add_get('/assets/{name:dashboard\\.css|dashboard\\.js}', asset)
    app.router.add_get('/api/state', snapshot)
    app.router.add_get('/api/image/{stream}', image)
    app.router.add_get('/ws', stream)
    return app


async def run(args):
    import cv2
    from cv_bridge import CvBridge, CvBridgeError
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, Imu, Image
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('blockcatcher_position_monitor')
    state = State(args.depth_max_m)
    bridge = CvBridge()

    def encode_frame(key, message):
        if time.monotonic() - state.last.get(key, -math.inf) < 0.125:
            return
        try:
            if key == 'depth':
                if message.encoding not in ('16UC1', '32FC1'):
                    return
                depth = bridge.imgmsg_to_cv2(message, desired_encoding='passthrough').astype(np.float32)
                if message.encoding == '16UC1':
                    depth *= 0.001
                valid = np.isfinite(depth) & (depth > 0) & (depth <= args.depth_max_m)
                gray = np.zeros(depth.shape, dtype=np.uint8)
                gray[valid] = (255 * (1 - depth[valid] / args.depth_max_m)).astype(np.uint8)
                frame = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
                frame[~valid] = 0
            else:
                frame = bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        except (CvBridgeError, cv2.error) as error:
            node.get_logger().warning(f'Could not encode {key}: {error}', throttle_duration_sec=5.0)
            return
        if ok:
            state.image(key, jpeg.tobytes(), message.width, message.height)

    subs = [node.create_subscription(typ, topic, callback, qos_profile_sensor_data)
            for typ, topic, callback in [
                (PointCloud2, '/livox/lidar', lambda msg: state.observe('lidar')),
                (Imu, '/livox/imu', lambda msg: state.observe('imu')),
                (PoseStamped, '/glim_ros/pose_corrected', state.position),
                (Odometry, '/glim_ros/odom', lambda msg: state.position(msg, 'odom_pose')),
                (String, '/cube_seg/instances', lambda msg: state.detections('camera_cubes', msg.data)),
                (String, '/cube_seg/instances_odom', lambda msg: state.detections('odom_cubes', msg.data)),
                (Image, args.rgb_topic, lambda msg: encode_frame('rgb', msg)),
                (Image, args.depth_topic, lambda msg: encode_frame('depth', msg)),
                (Image, args.overlay_topic, lambda msg: encode_frame('overlay', msg))]]
    runner = web.AppRunner(create_app(state))
    try:
        await runner.setup()
        await web.TCPSite(runner, args.host, args.port).start()
        print(f'BlockCatcher monitor: http://{args.host}:{args.port}', flush=True)
        while rclpy.ok():
            # Drain callbacks without blocking HTTP/WebSocket handling.
            deadline = time.monotonic() + .005
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0)
            await asyncio.sleep(.005)
    finally:
        await runner.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--rgb-topic', default='/cube_seg/demo_image')
    parser.add_argument('--depth-topic', default='/cube_seg/demo_depth')
    parser.add_argument('--overlay-topic', default='/cube_seg/overlay')
    parser.add_argument('--depth-max-m', type=float, default=6.0)
    args = parser.parse_args()
    if not math.isfinite(args.depth_max_m) or args.depth_max_m <= 0:
        parser.error('--depth-max-m must be positive and finite')
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        pass
