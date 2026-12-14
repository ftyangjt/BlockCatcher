import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from rclpy.node import Node
from std_msgs.msg import String

from cube_odom.track_slots import CubeSlotTracker


SPOTS = Path(__file__).resolve().parents[4] / "config/defaults/building_spots.yaml"


def make_tracker(**parameters):
    with patch.multiple(
        Node,
        __init__=Mock(return_value=None),
        declare_parameter=Mock(side_effect=lambda name, value: SimpleNamespace(value=parameters.get(name, value))),
        create_publisher=Mock(),
        create_subscription=Mock(),
        get_logger=Mock(),
    ):
        return CubeSlotTracker()


class BuildingSpotTest(unittest.TestCase):
    def setUp(self):
        self.tracker = make_tracker(building_spots_config=str(SPOTS))

    def test_initial_report_includes_all_regions(self):
        report = json.loads(self.tracker.output.publish.call_args.args[0].data)
        self.assertEqual(report["frame_id"], "map")
        self.assertTrue(report["geometry_verified"])
        self.assertEqual(report["building_spot_size"], 0.5)
        self.assertEqual([slot["id"] for slot in report["slots"]], list("ABCDEFGHIJ"))
        self.assertEqual(report["slots"][0]["zone"], "red")
        self.assertEqual(report["slots"][6]["level"], "L2")
        self.assertTrue(all(slot["present"] is None for slot in report["slots"]))

    def test_match_uses_square_boundary_and_platform_height(self):
        a, g = self.tracker.slots[0], self.tracker.slots[6]
        x, y, z = a["nominal_position_m"]
        self.assertEqual(self.tracker.matching_slot((x + 0.25, y - 0.25, z + 0.10))[1], 0)
        self.assertIsNone(self.tracker.matching_slot((x + 0.251, y, z + 0.10)))
        x, y, z = g["nominal_position_m"]
        self.assertIsNone(self.tracker.matching_slot((x, y, z - 0.10)))
        self.assertEqual(self.tracker.matching_slot((x, y, z + 0.10))[1], 6)

    def test_empty_platform_requires_clear_depth_and_consecutive_frames(self):
        slot = self.tracker.slots[0]
        camera = np.array(slot["nominal_position_m"]) + [0.0, 0.0, 0.8]
        downward = np.diag([1.0, -1.0, -1.0])
        info = SimpleNamespace(k=[450.0, 0.0, 320.0, 0.0, 450.0, 240.0, 0.0, 0.0, 1.0],
                               d=[0.0] * 5, width=640, height=480)
        plane = np.full((480, 640), 0.8)
        occluded = plane.copy()
        occluded[230:250, 310:330] = 0.5
        self.assertFalse(self.tracker.is_clear(slot, (camera, downward, info, occluded), []))
        self.assertFalse(self.tracker.is_clear(slot, (camera, downward, info, plane), [[310, 230, 330, 250]]))

        self.tracker.depth_observation = Mock(return_value=(camera, downward, info, plane))
        for sec in range(1, 4):
            message = String(data=json.dumps({"frame_id": "map", "stamp": {"sec": sec, "nanosec": 0},
                                               "instances": []}))
            self.tracker.on_report(message)
            self.assertIs(slot["present"], None if sec < 3 else False)

    def test_extreme_projection_skips_depth_sampling(self):
        slot = self.tracker.slots[0]
        camera = np.array(slot["nominal_position_m"]) + [0.0, 0.0, 0.8]
        observation = (camera, np.diag([1.0, -1.0, -1.0]), SimpleNamespace(width=640, height=480),
                       np.full((480, 640), 0.8))
        pixels = np.array([[320.0, 240.0], [1e25, 1e25]])
        with patch("cube_odom.track_slots.project_pixels", return_value=pixels), np.errstate(invalid="raise"):
            self.assertFalse(self.tracker.is_clear(slot, observation, []))

    def test_custom_point_mode_keeps_its_distance_tolerance(self):
        tracker = make_tracker(slot_ids=["custom"], slot_positions_map_m=[1.0, 2.0, 0.6])
        self.assertEqual(tracker.matching_slot((1.0, 2.0, 0.65))[1], 0)
        self.assertIsNone(tracker.matching_slot((1.20, 2.0, 0.65)))
