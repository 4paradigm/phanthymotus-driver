from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

import tempfile
import threading
import time
import map_waypoints


class WaypointTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = self.directory.name + "/points.json"
        pose = {"position": {"x": 0, "y": 2, "z": 0},
                "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}
        self.data = SimpleNamespace(lock=threading.Lock(), values={
            "odometry": {"header": {"frame_id": "map"}, "pose": {"pose": pose}},
            "odometry_received_at": time.monotonic()})

    def card(self, map_id):
        return map_waypoints.MapWaypoints(self.data, {"map_id": map_id, "storage_path": self.path})

    def test_restart_and_map_isolation(self):
        self.assertEqual("saved", self.card("floor1").dispatch("save", {"name": "dock"})["state"])
        self.assertEqual(2, self.card("floor1").dispatch("get", {"name": "dock"})["point"]["y"])
        self.assertEqual("not_found", self.card("floor2").dispatch("get", {"name": "dock"})["state"])

    def test_stale_pose_and_wrong_frame_are_rejected(self):
        self.data.values["odometry_received_at"] -= 5
        self.assertEqual("odometry_stale_or_missing",
                         self.card("floor1").dispatch("save", {"name": "dock"})["error"])
        self.data.values["odometry_received_at"] = time.monotonic()
        self.data.values["odometry"]["header"]["frame_id"] = "odom"
        self.assertEqual("invalid_map_pose",
                         self.card("floor1").dispatch("save", {"name": "dock"})["error"])
