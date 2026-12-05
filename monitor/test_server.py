"""Run with: /usr/bin/python3 -m unittest discover -s monitor -v"""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from aiohttp.test_utils import TestClient, TestServer
from server import State, create_app, load_building_layout


def pose(x=1., stamp=12.):
    return NS(header=NS(frame_id='map', stamp=NS(sec=int(stamp), nanosec=0)),
              pose=NS(position=NS(x=x,y=2.,z=3.), orientation=NS(x=0.,y=0.,z=0.,w=1.)))


class StateTests(unittest.TestCase):
    def test_no_data_and_stale_data(self):
        s=State()
        self.assertFalse(s.snapshot()['status']['pose']['online'])
        s.observe('imu',10);s.observe('imu',10.005)
        self.assertAlmostEqual(s.snapshot(now=10.01)['status']['imu']['hz'],200)
        self.assertFalse(s.snapshot(now=13)['status']['imu']['online'])
        self.assertEqual(s.snapshot(now=16)['status']['imu']['hz'],0)

    def test_invalid_pose_does_not_refresh_status(self):
        s=State();s.position(pose());s.position(pose(math.nan))
        self.assertEqual(s.seq,1)
        self.assertEqual(s.pose['x'],1.)
        self.assertEqual(s.pose['yaw'],0.)

    def test_building_layout_and_occupancy_use_matching_geometry(self):
        layout = load_building_layout(Path(__file__).resolve().parents[1] / 'config/defaults/building_spots.yaml')
        self.assertEqual([spot['id'] for spot in layout['spots']], list('ABCDEFGHIJ'))
        self.assertEqual([platform['size_m'] for platform in layout['platforms']], [6.0, 3.0])
        self.assertEqual(layout['spot_size_m'], 0.5)
        state = State(building_layout=layout)
        self.assertIsNone(state.snapshot()['building_report'])

        report = dict(frame_id='map', building_spot_size=0.5, stamp=dict(sec=12, nanosec=0), slots=[
            dict(id=spot['id'], nominal_position_m=spot['position'], level=spot['level'], zone=spot['zone'],
                 present=None, position_map_m=None, last_observed_stamp=None) for spot in layout['spots']
        ])
        report['slots'][0].update(present=True, position_map_m=[7.50, -2.0, 0.72],
                                  last_observed_stamp=dict(sec=11, nanosec=500_000_000))
        report['slots'][1].update(present=False, last_observed_stamp=dict(sec=12, nanosec=0))
        state.building_states(json.dumps(report))
        snapshot = state.snapshot()
        self.assertTrue(snapshot['status']['building_spots']['online'])
        self.assertEqual(snapshot['building_report']['slots']['A'], dict(
            present=True, position_map_m=[7.50, -2.0, 0.72], last_observed_at=11.5))
        self.assertIs(snapshot['building_report']['slots']['B']['present'], False)
        self.assertIsNone(snapshot['building_report']['slots']['C']['present'])

        report['slots'][0]['nominal_position_m'] = [0, 0, 0]
        report['slots'][0]['present'] = False
        state.building_states(json.dumps(report))
        self.assertTrue(state.snapshot()['building_report']['slots']['A']['present'])


class HttpTests(unittest.IsolatedAsyncioTestCase):
    async def test_http_and_websocket_stream_update(self):
        s=State()
        async with TestClient(TestServer(create_app(s))) as c:
            response=await c.get('/')
            self.assertEqual(response.status,200)
            self.assertEqual(response.headers['Cache-Control'], 'no-cache')
            content = await response.text()
            self.assertIn('Perception &amp; odometry', content)
            self.assertIn('/assets/dashboard.js?v=2', content)
            ws=await c.ws_connect('/ws')
            self.assertIsNone((await ws.receive_json())['pose'])
            s.position(pose(4.))
            msg=await ws.receive_json()
            self.assertEqual(msg['pose']['x'],4.)
            self.assertTrue(msg['status']['pose']['online'])
            snapshot = await c.get('/api/state')
            self.assertEqual(snapshot.headers['Cache-Control'], 'no-store')
            self.assertEqual((await snapshot.json())['seq'], 1)
            await ws.close()

    async def test_camera_preview_and_odom_report(self):
        s = State(depth_max_m=8.0)
        s.image('depth', b'jpeg bytes', 640, 480)
        s.detections('odom_cubes', '{"frame_id":"odom","transform_status":"transformed",'
                     '"instances":[{"position_odom_m":[1,2,3],"polygon_xy":[[1,2]]}]}')
        async with TestClient(TestServer(create_app(s))) as c:
            preview = await c.get('/api/image/depth')
            self.assertEqual(preview.content_type, 'image/jpeg')
            self.assertEqual(await preview.read(), b'jpeg bytes')
            self.assertEqual((await c.get('/api/image/rgb')).status, 404)
            for asset in ('dashboard.css', 'dashboard.js'):
                response = await c.get(f'/assets/{asset}?v=2')
                self.assertEqual(response.status, 200)
                self.assertEqual(response.headers['Cache-Control'], 'no-cache')
            snapshot = await (await c.get('/api/state')).json()
            self.assertEqual(snapshot['depth_max_m'], 8.0)
            self.assertEqual(snapshot['images']['depth']['width'], 640)
            instance = snapshot['reports']['odom_cubes']['instances'][0]
            self.assertEqual(instance['position_odom_m'], [1, 2, 3])
            self.assertNotIn('polygon_xy', instance)


if __name__=='__main__':unittest.main()
