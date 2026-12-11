"""Odometry contract: unknown axes stay null; no hardware or control."""
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path[:0] = [str(ROOT), str(DRIVER)]
from odometry import OdometryStatus, project_odometry, odom_interface
from common.odom import parse_interface
from device import M20Nodes, M20StatePlugin


def raw(child=""):
    return {"header": {"frame_id": "map", "stamp": {"sec": 7, "nanosec": 100}},
            "child_frame_id": child,
            "pose": {"pose": {"position": {"x": 2., "y": 3., "z": 4.},
                              "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.}},
                     "covariance": [0.]*36},
            "twist": {"twist": {"linear": {"x": .1, "y": .2, "z": -3.},
                               "angular": {"x": 0., "y": 0., "z": .3}},
                      "covariance": [0.]*36}}


class OdometryContractTests(unittest.TestCase):
    def test_historical_empty_child_frame_is_not_body_velocity(self):
        s=project_odometry(raw(), 123456)
        self.assertEqual("motus.odom/1", s["schema"])
        self.assertEqual(123456, s["stamp_ms"])
        self.assertEqual([None]*6, s["twist"])
        self.assertIsNone(s["pose"])
        self.assertEqual("map", s["vendor"]["ros_odometry"]["header"]["frame_id"])
        self.assertEqual("", s["vendor"]["ros_odometry"]["child_frame_id"])
        self.assertFalse(s["vendor"]["control_usable"])

    def test_nonfinite_raw_is_null(self):
        source=raw()
        source["twist"]["twist"]["linear"]["z"]=float("nan")
        s=project_odometry(source, 10)
        self.assertIsNone(s["vendor"]["ros_odometry"]["twist"]["twist"]["linear"]["z"])
        json.dumps(s, allow_nan=False)

    def test_interface_declares_no_verified_axes(self):
        interface=odom_interface()
        self.assertEqual((), parse_interface(interface).provides)
        self.assertEqual("received", interface["timing"]["stamp_source"])
        self.assertEqual("none", interface["pose_drift"])

    def test_cache_fresh_stale_and_invalid(self):
        clock=Mock(return_value=1.)
        cache=OdometryStatus(clock=clock)
        self.assertEqual("waiting", cache.snapshot()["data_status"])
        cache.update(raw())
        self.assertEqual("fresh", cache.snapshot()["data_status"])
        clock.return_value=2.01
        self.assertEqual("stale", cache.snapshot()["data_status"])
        self.assertIsNone(cache.snapshot()["sample"])
        cache.update({})
        self.assertEqual("invalid", cache.snapshot()["data_status"])

    def test_stream_uses_shared_format(self):
        nodes=object.__new__(M20Nodes)
        nodes.odometry_status=OdometryStatus()
        nodes.streams={"odometry": {"topic": "/robot/lynx_m20/odometry", "robot_topic": "/ODOM", "format": "state/odom"}}
        pub=Mock()
        with patch("device.jsonable", return_value=raw()):
            nodes._callback("odometry", pub, as_json=True, string_type=NS)(object())
        self.assertEqual("motus.odom/1", json.loads(pub.publish.call_args.args[0].data)["schema"])
        result=M20StatePlugin(nodes).dispatch("info", {"_tool_name": "odometry"})
        self.assertEqual("state/odom", result["topic_out"][0]["format"])
        self.assertEqual([], result["odom_interface"]["provides"])
        self.assertFalse(result["control_usable"])

    def test_standard_pro_gate_preserved(self):
        source=(DRIVER / "device.py").read_text(encoding="utf-8")
        self.assertIn('if self.is_pro:', source)
        self.assertIn('("odometry", Odometry, "/ODOM", "state/odom", 10)', source)
        self.assertNotIn("name: odometry,", (DRIVER / "driver.yaml").read_text(encoding="utf-8"))
