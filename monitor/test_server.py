"""Run with: /usr/bin/python3 -m unittest discover -s monitor -v"""
import math
from types import SimpleNamespace as NS
import unittest
from aiohttp.test_utils import TestClient, TestServer
from server import State, create_app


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


class HttpTests(unittest.IsolatedAsyncioTestCase):
    async def test_http_and_websocket_stream_update(self):
        s=State()
        async with TestClient(TestServer(create_app(s))) as c:
            response=await c.get('/')
            self.assertEqual(response.status,200)
            self.assertIn('实时位置监测',await response.text())
            ws=await c.ws_connect('/ws')
            self.assertIsNone((await ws.receive_json())['pose'])
            s.position(pose(4.))
            msg=await ws.receive_json()
            self.assertEqual(msg['pose']['x'],4.)
            self.assertTrue(msg['status']['pose']['online'])
            self.assertEqual((await (await c.get('/api/state')).json())['seq'],1)
            await ws.close()


if __name__=='__main__':unittest.main()
