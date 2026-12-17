import json
import unittest
import zlib
from pathlib import Path
from types import SimpleNamespace

import yaml

from common import camera_info, odom
from common.vendor_runtime import DriverBundle
from primebot.q1_navigation_preflight.preflight import (
    DEPTH_BYTES, DEPTH_FORMAT, NavigationPreflight, depth_coverage,
)

RGB = "/primebot_q1/camera_rgb"
DEPTH = RGB + "/visual_depth"
ODOM = "/primebot_q1/state/odom"


def image(fmt, data, sec=0, frame=""):
    return SimpleNamespace(format=fmt, data=data, header=SimpleNamespace(
        frame_id=frame, stamp=SimpleNamespace(sec=sec, nanosec=0)))


class PreflightTest(unittest.TestCase):
    def setUp(self):
        self.now = 3.0
        self.callbacks = {}
        self.card = NavigationPreflight(self.subscribe, self.callbacks.pop,
                                        lambda: self.now, lambda: 1000 + self.now)
        self.bundle = DriverBundle([self.card])

    def subscribe(self, kind, topic, callback):
        self.callbacks[kind] = callback
        return kind

    def call(self, action, **kwargs):
        return self.bundle.dispatch("navi_preflight", {"action": action, **kwargs})

    def start(self, **kwargs):
        return self.call("start", input_topic=RGB, input_topics=[ODOM, RGB, DEPTH], **kwargs)

    def feed(self, rgb_sec=1003, depth_sec=0):
        self.callbacks["rgb"](image("image/jpeg", b"\xff\xd8", rgb_sec, "optical"))
        self.callbacks["depth"](image(DEPTH_FORMAT, zlib.compress(b"\x00\x04" * (DEPTH_BYTES // 2)),
                                      depth_sec, "optical" if depth_sec else ""))
        self.callbacks["odom"](SimpleNamespace(data=json.dumps(odom.build_sample(
            stamp_ms=int((1000 + self.now) * 1000), twist=[0, 0, None, None, None, 0]))))

    def test_card_name_matches_driver_metadata(self):
        metadata_path = Path(__file__).resolve().parents[1] / "driver.yaml"
        metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
        self.assertEqual(metadata["cards"], [{"name": "navi_preflight", "type": "processor"}])
        self.assertEqual([tool["name"] for tool in self.bundle.get_all_tools()], ["navi_preflight"])
        self.assertEqual(self.bundle.dispatch("navi_preflight", {}), self.call("info"))

    def test_schema_advertises_lifecycle_and_start_parameters(self):
        schema = self.bundle.get_all_tools()[0]["inputSchema"]
        properties = schema["properties"]
        actions = schema["x-action-params"]
        self.assertEqual(set(properties["action"]["enum"]), {"start", "stop", "info"})
        self.assertEqual(set(actions), {"start", "stop", "info"})
        self.assertEqual(actions["start"]["params"], ["input_topic", "input_topics", "camera_info"])
        self.assertEqual(actions["stop"]["params"], [])
        self.assertEqual(actions["info"]["params"], [])
        self.assertEqual(properties["input_topic"]["type"], "string")
        self.assertEqual(properties["input_topics"]["type"], "array")
        self.assertEqual(properties["input_topics"]["items"]["type"], "string")
        camera_list, camera_mapping, camera_null = properties["camera_info"]["oneOf"]
        self.assertEqual(camera_list["type"], "array")
        self.assertEqual(camera_mapping["type"], "object")
        self.assertEqual(camera_null["type"], "null")
        self.assertEqual(camera_list["items"], camera_mapping["additionalProperties"])
        self.assertEqual(camera_list["items"]["properties"]["schema"]["const"], camera_info.SCHEMA)

    def test_monitor_topic_is_advertised_in_tool_and_info(self):
        port, = self.bundle.get_all_tools()[0]["topic_out"]
        self.assertEqual((port["topic"], port["format"]),
                         ("/primebot_q1/navi_preflight", "data/json"))
        self.assertEqual(self.call("info")["topic_out"], [port])
        self.assertEqual(self.start()["topic_out"], [port])

    def test_monitor_reports_current_checks_and_clears_stopped_values(self):
        cam = camera_info.build(topic=RGB, id="primebot/q1/rgb", width=640, height=464,
                                K=[400, 0, 320, 0, 400, 232, 0, 0, 1], source="measured")
        self.start(camera_info=[cam])
        waiting = self.card.monitor_status()
        self.assertEqual(waiting["rgb"]["state"], "waiting")
        self.assertIsNone(waiting["depth"]["valid_fraction"])

        self.feed(depth_sec=1003)
        snapshot = json.loads(json.dumps(self.card.monitor_status()))
        for field in ("state", "input_checks_passed", "blockers", "rgb_depth_header_match",
                      "camera_intrinsics_declared", "camera_info_source"):
            self.assertEqual(snapshot[field], self.call("info")[field])
        self.assertTrue(snapshot["input_checks_passed"])
        self.assertEqual(snapshot["blockers"], [])
        self.assertEqual([snapshot[kind]["state"] for kind in ("rgb", "depth", "odom")],
                         ["ok", "ok", "ok"])
        self.assertEqual(snapshot["depth"]["arrival_age_ms"], 0)
        self.assertEqual(snapshot["depth"]["valid_fraction"], 1.0)

        self.now += 2.1
        stale = self.card.monitor_status()
        self.assertFalse(stale["input_checks_passed"])
        self.assertEqual(stale["depth"]["state"], "stale")
        self.assertIn("depth:stale", stale["blockers"])
        self.call("stop")
        idle = self.card.monitor_status()
        self.assertEqual(idle["state"], "idle")
        self.assertEqual(idle["depth"], waiting["depth"])
        self.assertFalse(idle["input_checks_passed"])

    def test_current_depth_has_no_rgb_header(self):
        self.assertEqual(self.start()["state"], "running")
        self.feed()
        result = self.call("info")
        self.assertTrue(all(x["state"] == "ok" for x in result["streams"].values()))
        self.assertEqual(result["streams"]["depth"]["valid_fraction"], 1.0)
        self.assertEqual(result["blockers"], ["rgb_depth_frame_unverified", "camera_intrinsics_missing"])

    def test_start_accepts_standard_camera_info_list(self):
        cam = camera_info.build(topic=RGB, id="primebot/q1/rgb", width=640, height=464,
                                K=[400, 0, 320, 0, 400, 232, 0, 0, 1], source="measured")
        result = self.start(camera_info=[cam])
        self.assertEqual(result["state"], "running")
        self.assertEqual(set(self.callbacks), {"rgb", "depth", "odom"})
        self.assertTrue(result["camera_intrinsics_declared"])
        self.assertEqual(result["camera_info_source"], "measured")

    def test_only_exact_frame_matches_and_stale_streams_fall_out(self):
        cam = camera_info.build(topic=RGB, id="primebot/q1/rgb", width=1280, height=720,
                                K=[600, 0, 640, 0, 600, 360, 0, 0, 1], source="measured")
        self.start(camera_info={RGB: cam})
        self.feed(depth_sec=1002)
        self.assertFalse(self.call("info")["rgb_depth_header_match"])
        self.feed(depth_sec=1003)
        self.assertTrue(self.call("info")["input_checks_passed"])
        self.now += 2.01
        self.assertEqual(self.call("info")["streams"]["depth"]["state"], "stale")
        self.assertFalse(self.call("info")["input_checks_passed"])

    def test_lifecycle_and_invalid_pair(self):
        with self.assertRaises(ValueError):
            self.call("start", input_topics=[RGB, "/other_camera/visual_depth", ODOM])
        self.assertEqual(self.call("info")["state"], "idle")
        self.start()
        callback = self.callbacks["rgb"]
        self.start()
        self.assertEqual(self.call("stop"), {"state": "idle"})
        self.assertFalse(self.callbacks)
        self.start()
        callback(image("image/jpeg", b"\xff\xd8", 1003, "optical"))
        self.assertEqual(self.call("info")["streams"]["rgb"]["state"], "waiting")
        self.bundle.stop_all()
        self.assertFalse(self.callbacks)

    def test_rejects_bad_depth_and_odometry(self):
        self.start()
        self.callbacks["depth"](image(DEPTH_FORMAT, zlib.compress(bytes(DEPTH_BYTES))))
        self.assertEqual(self.call("info")["streams"]["depth"]["state"], "invalid")
        self.callbacks["odom"](SimpleNamespace(data='{"schema":"motus.odom/1","twist":[]}'))
        self.assertEqual(self.call("info")["streams"]["odom"]["state"], "invalid")

    def test_depth_decompression_checks_output_and_trailing_data(self):
        for data in (b"", b"bad", zlib.compress(bytes(DEPTH_BYTES + 1)),
                     zlib.compress(bytes(DEPTH_BYTES - 1)), zlib.compress(bytes(DEPTH_BYTES)) + b"junk",
                     zlib.compress(bytes(DEPTH_BYTES))[:-1]):
            with self.subTest(length=len(data)), self.assertRaises(ValueError):
                depth_coverage(data)
        self.assertEqual(depth_coverage(zlib.compress(b"\x00\x01\x00\x00" * (DEPTH_BYTES // 4))), .5)
