#!/usr/bin/env python3
"""ROS 2 position stream and local web dashboard."""
import argparse
import asyncio
from collections import deque
import math
from pathlib import Path
import time
import uuid

from aiohttp import web


class State:
    def __init__(self):
        self.started = time.monotonic()
        self.run_id = str(uuid.uuid4())
        self.events = {key: deque(maxlen=2500) for key in ('lidar', 'imu', 'pose')}
        self.last = {}
        self.pose = None
        self.seq = 0

    def observe(self, key, now=None):
        now = time.monotonic() if now is None else now
        self.events[key].append(now)
        self.last[key] = now

    def position(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        norm = math.sqrt(sum(v*v for v in values[3:]))
        if not all(math.isfinite(v) for v in values) or norm < 1e-6:
            return
        x, y, z, w = (v / norm for v in values[3:])
        self.observe('pose')
        self.seq += 1
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose = dict(x=p.x, y=p.y, z=p.z,
                         yaw=math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))),
                         stamp=stamp, frame=msg.header.frame_id)

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        status = {}
        for key, events in self.events.items():
            recent = [t for t in events if t >= now-5]
            age = max(0, now-self.last[key]) if key in self.last else None
            rate = (len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 and recent[-1]>recent[0] else 0
            status[key] = dict(hz=rate, age_s=age, online=age is not None and age < 2)
        return dict(run_id=self.run_id, seq=self.seq, uptime_s=now-self.started,
                    pose=self.pose, status=status,
                    stamp_age_s=time.time()-self.pose['stamp'] if self.pose else None)


def create_app(state):
    app = web.Application()
    async def index(request):
        return web.FileResponse(Path(__file__).with_name('index.html'))
    async def snapshot(request):
        return web.json_response(state.snapshot())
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
    app.router.add_get('/api/state', snapshot)
    app.router.add_get('/ws', stream)
    return app


async def run(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, Imu
    from geometry_msgs.msg import PoseStamped
    rclpy.init()
    node = rclpy.create_node('blockcatcher_position_monitor')
    state = State()
    subs = [node.create_subscription(typ, topic, callback, qos_profile_sensor_data)
            for typ, topic, callback in [
                (PointCloud2, '/livox/lidar', lambda msg: state.observe('lidar')),
                (Imu, '/livox/imu', lambda msg: state.observe('imu')),
                (PoseStamped, '/glim_ros/pose_corrected', state.position)]]
    runner = web.AppRunner(create_app(state))
    try:
        await runner.setup()
        await web.TCPSite(runner, args.host, args.port).start()
        print(f'位置监测：http://{args.host}:{args.port}（Ctrl+C 停止）', flush=True)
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
    try:
        asyncio.run(run(parser.parse_args()))
    except KeyboardInterrupt:
        pass
