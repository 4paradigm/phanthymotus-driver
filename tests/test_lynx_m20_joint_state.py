"""M20 joint status card tests with ROS messages replaced at the bridge boundary."""

import importlib.util
import io
import json
import math
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import basic_server, joint_state as card

with patch.dict(sys.modules, {"basic_server": basic_server}):
    from deep_robotics.lynx_m20.device import M20Nodes


def sample_rows():
    # Hardware uses ASCII slot names. data_id is a changing sample counter.
    return [{"name": list(str(i).encode().ljust(4, b"\0")), "data_id": 45743 - i,
             "position": math.radians(i - 5), "velocity": -0.01 * i,
             "motion_temp": 30 + i, "driver_temp": 40 + i} for i in range(16)]


class JointStateTests(unittest.TestCase):
    def setUp(self):
        modules = {"sensor_msgs.msg": SimpleNamespace(CompressedImage=lambda: SimpleNamespace(header=SimpleNamespace())),
                   "std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}
        imports = patch.dict(sys.modules, modules)
        imports.start()
        self.addCleanup(imports.stop)
        self.preview, self.data = Mock(), Mock()
        self.nodes = object.__new__(M20Nodes)
        self.nodes.lock = threading.Lock()
        self.nodes.values, self.nodes._received_at = {}, {}
        self.nodes.streams = {"joints": {"topic": "/raw/joints", "robot_topic": "/JOINTS_DATA"}}
        self.nodes.robot, self.nodes.core = Mock(), Mock()
        self.nodes.core.errors.return_value = {}
        self.nodes.core.create_publisher.side_effect = [self.preview, self.data]
        self.plugin = card.M20JointStatePlugin(self.nodes, "test")
        self.addCleanup(self.plugin.stop)
        self.bundle = DriverBundle([self.plugin])

    def receive(self, rows, age=0):
        self.nodes.values["joints"] = {"data": {"joints_data": rows}}
        self.nodes._received_at["joints"] = time.monotonic() - age

    def call(self, action):
        return self.bundle.dispatch("joint_state", {"action": action})

    def test_all_48_readings_follow_joint_names_and_controller_units(self):
        self.receive(sample_rows()[::-1])
        sample = self.call("query")
        self.assertEqual("fresh", sample["state"])
        self.assertEqual(48, len(sample.keys() - {"age_s", "state"}))
        for leg_index, leg in enumerate(("fl", "fr", "hl", "hr")):
            for joint_index, axis in enumerate(("hipx", "hipy", "knee", "wheel")):
                i = 4 * leg_index + joint_index
                base = f"{leg}_{axis}"
                if axis == "wheel":
                    self.assertAlmostEqual(-0.01 * i, sample[base + "_rad_s"])
                else:
                    self.assertAlmostEqual(i - 5, sample[base + "_deg"])
                self.assertEqual(30 + i, sample[base + "_motor_c"])
                self.assertEqual(40 + i, sample[base + "_driver_c"])

    def test_names_take_precedence_over_ids_and_only_complete_unnamed_ids_are_used(self):
        rows = sample_rows()
        expected = card.readings(rows)
        for i, row in enumerate(rows):
            row["data_id"] = 16 - i
        rows[0]["name"] = list(b"FLHX")
        rows[15]["name"] = "HRWH"
        self.assertEqual(expected, card.readings(rows[::-1]))
        for i, row in enumerate(rows):
            row.update(name=[0] * 4, data_id=i + 1)
        self.assertEqual(expected, card.readings(rows[::-1]))
        rows[0]["data_id"] = 2
        self.assertTrue(all(value is None for value in card.readings(rows).values()))

    def test_missing_temperatures_and_bad_names_never_become_real_zeros(self):
        rows = sample_rows()
        rows[0]["motion_temp"] = float("nan")
        rows[1]["driver_temp"] = True
        rows[11]["velocity"] = float("inf")
        rows[3]["velocity"] = 0
        rows[4]["name"] = rows[5]["name"]
        rows[6]["name"] = [256, 1, 0, 0]
        rows[7].pop("driver_temp")
        self.receive(rows)
        sample = self.call("query")
        self.assertEqual("partial", sample["state"])
        for key in ("fl_hipx_motor_c", "fl_hipy_driver_c", "hl_wheel_rad_s", "fr_hipx_deg", "fr_hipy_deg",
                    "fr_knee_deg", "fr_wheel_driver_c"):
            self.assertIsNone(sample[key])
        self.assertEqual(0, sample["fl_wheel_rad_s"])
        self.assertEqual(40, sample["fl_hipx_driver_c"])
        json.dumps(sample, allow_nan=False)

    def test_stale_invalid_and_recovered_frames(self):
        self.assertEqual("waiting", self.call("query")["state"])
        self.receive(sample_rows(), age=4)
        stale = self.call("query")
        self.assertEqual("stale", stale["state"])
        self.assertIsNone(stale["hr_wheel_driver_c"])
        self.receive(sample_rows()[:15])
        self.assertEqual("invalid", self.call("query")["state"])
        blank = [dict(row, name=[32] * 4, data_id=0) for row in sample_rows()]
        self.receive(blank)
        self.assertEqual(55, self.call("query")["hr_wheel_driver_c"])
        self.assertEqual("fresh", self.call("info")["data_state"])

    def test_monitor_lifecycle_and_independent_query(self):
        self.receive(sample_rows())
        outputs = [{"topic": "/test/state/joint_state/preview", "format": "image/jpeg"},
                   {"topic": "/test/state/joint_state", "format": "data/json"}]
        self.assertEqual(outputs, self.plugin.get_tool()["topic_out"])
        self.assertEqual("ready", self.call("info")["state"])
        self.assertEqual(outputs, self.call("start")["topic_out"])
        stream = self.plugin._stream
        with patch.object(card, "render_panel", return_value=b"jpeg"):
            self.plugin._publish(stream, self.call("query"))
            self.assertEqual(b"jpeg", bytes(self.preview.publish.call_args.args[0].data))
            payload = json.loads(self.data.publish.call_args.args[0].data)
            self.assertEqual(55, payload["hr_wheel_driver_c"])
            self.assertEqual("idle", self.call("stop")["state"])
            self.plugin._publish(stream, self.call("query"))
        self.preview.publish.assert_called_once()
        self.data.publish.assert_called_once()
        self.assertEqual("fresh", self.call("query")["state"])
        self.nodes.robot.create_subscription.assert_not_called()
        with self.assertRaises(ValueError):
            self.call("control")

    def test_preview_in_flight_cannot_leak_after_stop_and_restart(self):
        def restart(sample):
            self.call("stop")
            self.call("start")
            return b"obsolete"

        self.call("start")
        with patch.object(card, "render_panel", side_effect=restart):
            self.plugin._publish(self.plugin._stream, self.call("query"))
        self.data.publish.assert_called_once()
        self.preview.publish.assert_not_called()

    def test_sample_errors_log_only_on_change_or_after_recovery(self):
        self.call("start")
        samples = [ValueError, ValueError, OSError, {}, OSError]
        with patch.object(self.plugin._closed, "wait", side_effect=[False] * len(samples) + [True]), \
                patch.object(self.plugin, "_sample", side_effect=samples), \
                patch.object(self.plugin, "_publish"), patch("builtins.print") as log:
            self.plugin._run()
        self.assertEqual([f"[joint_state] sample failed ({name})" for name in ("ValueError", "OSError", "OSError")],
                         [call.args[0] for call in log.call_args_list])

    def test_outputs_fail_and_recover_independently(self):
        image, data = (out["topic"] for out in self.call("start")["topic_out"])
        self.data.publish.side_effect = [ValueError, None, None]
        with patch.object(card, "render_panel", side_effect=[b"jpeg", OSError, b"jpeg"]):
            self.plugin._publish(self.plugin._stream, self.call("query"))
            self.preview.publish.assert_called_once()
            self.assertEqual({data: "ValueError"}, self.call("info")["publish_errors"])
            self.plugin._publish(self.plugin._stream, self.call("query"))
            self.assertEqual(2, self.data.publish.call_count)
            self.assertEqual({image: "OSError"}, self.call("info")["publish_errors"])
            self.plugin._publish(self.plugin._stream, self.call("query"))
            self.assertEqual({}, self.call("info")["publish_errors"])

    def test_info_reports_only_joint_state_bridge_errors(self):
        self.receive(sample_rows())
        image, data = (out["topic"] for out in self.call("start")["topic_out"])
        errors = self.nodes.core.errors.return_value
        errors.update({image: "publish_failed", data: "worker_exited", "/raw/joints": "publish_failed"})
        info = self.call("info")
        self.assertEqual(("running", "fresh"), (info["state"], info["data_state"]))
        self.assertEqual({image: "publish_failed", data: "worker_exited"}, info["publish_errors"])
        self.assertNotIn("last_publish_error", info)
        del errors[image]
        self.assertEqual({data: "worker_exited"}, self.call("info")["publish_errors"])
        del errors[data]
        self.assertEqual({}, self.call("info")["publish_errors"])

    @unittest.skipUnless(importlib.util.find_spec("PIL"), "preview requires the image's python3-pil")
    def test_jpeg_contains_a_full_frame_even_while_waiting(self):
        from PIL import Image, ImageFont

        # Local runners may not have the image's Chinese font installed.
        font = next((p for p in ("/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
                                 "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                                 "C:/Windows/Fonts/msyh.ttc") if Path(p).is_file()), None)
        if not font:
            self.skipTest("no test TrueType font installed")
        with patch.object(card, "_font", side_effect=lambda size: ImageFont.truetype(font, size)):
            for sample in (self.call("query"), dict(card.readings(sample_rows()), state="fresh")):
                with Image.open(io.BytesIO(card.render_panel(sample))) as image:
                    self.assertEqual(("JPEG", (880, 704)), (image.format, image.size))
                    image.verify()
