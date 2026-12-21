"""Replay timestamped RGB-D and delayed VOP through the public card interface."""
import base64
import io
from pathlib import Path
import sys
import unittest
import zlib

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place import PickPlacePlugin
from agibot.A3.pick_place.demo import fixture
from agibot.A3.pick_place.streaming import RGB, DEPTH, ObservationHistory
from agibot.A3.cameras import stream_id


class StreamTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.8
        self.card = PickPlacePlugin(clock=lambda: self.now)
        stream = io.BytesIO()
        Image.new("RGB", (320, 240)).save(stream, "JPEG")
        self.rgb = stream.getvalue()
        self.profile = fixture(100.)["profile"]
        self.profile.update(image_size=[640, 480], K=[500, 0, 320, 0, 500, 240, 0, 0, 1])
        self.meta = {"clock_domain": "unix", "rectified": True,
                     "depth_registered_to": RGB, "vop_camera_id": stream_id(RGB),
                     "calibration_id": self.profile["calibration_id"]}

    def frame(self, stream, stamp, data):
        return self.card.dispatch("stream_frame", {"frame": {"stream": stream,
            "captured_at_s": stamp, "data_base64": base64.b64encode(data).decode()}})

    def pair(self, stamp, depth_mm, skew=.005):
        self.assertTrue(self.frame(RGB, stamp, self.rgb)["ok"])
        depth = zlib.compress(np.full((480, 640), depth_mm, dtype="<u2").tobytes())
        self.assertTrue(self.frame(DEPTH, stamp + skew, depth)["ok"])

    def observe(self, stamp, label="fixture", **extra):
        return self.card.dispatch("stream_observe", {"vop": {"image_stamp": stamp,
            "timestamp": self.now, "objects": [{"name": "fixture", "confidence": .9,
            "bbox": [100, 80, 160, 120]}]}, "provenance": self.meta,
            "profile": self.profile, "target_label": label, "place_id": "tray", **extra})

    def test_delayed_detection_uses_original_depth_not_latest(self):
        self.pair(100., 1000)
        self.pair(100.5, 1400)
        result = self.observe(100.)
        self.assertTrue(result["ok"], result)
        self.assertAlmostEqual(result["depth_stamp"], 100.005)
        self.assertAlmostEqual(result["preview"]["surface_point_base_m"][2], 1.)
        self.assertEqual(result["hardware_commands_sent"], 0)
        self.assertIsNone(self.card.plan)
        self.assertTrue(self.observe(100.5)["ok"])
        self.assertEqual(self.observe(100.)["code"], "OLD_DETECTION")

    def test_missing_rgb_depth_and_registration(self):
        self.assertEqual(self.observe(100.)["code"], "RGB_FRAME_NOT_FOUND")
        self.pair(100., 1000, skew=.1)
        self.assertEqual(self.observe(100.)["code"], "DEPTH_FRAME_NOT_FOUND")
        self.pair(100.5, 1000)
        self.meta["rectified"] = False
        self.assertEqual(self.observe(100.5)["code"], "INVALID_INPUT")

    def test_stale_and_stop_reset_feedback(self):
        self.pair(100., 1000)
        self.assertTrue(self.observe(100.)["ok"])
        self.now = 102.
        status = self.card.dispatch("stream_status", {})
        self.assertEqual(status["rgb_frames"], 0)
        self.assertIsNone(status["latest_feedback"])
        self.assertEqual(self.observe(100.)["code"], "STALE_DETECTION")
        self.card.dispatch("stop", {})
        self.assertEqual(self.card.dispatch("stream_status", {})["code"], "PLUGIN_STOPPED")
        self.card.dispatch("start", {})
        self.assertEqual(self.card.dispatch("stream_status", {})["depth_frames"], 0)

    def test_card_joint_association(self):
        from agibot.A3.pick_place.samples import synthetic_files, decode
        self.now = 100.2
        self.pair(100., 1000)
        self.assertTrue(self.observe(100.)["ok"])
        groups = decode(synthetic_files()["joints.json"])["groups"]
        for name, group in groups.items():
            result = self.card.dispatch("stream_joint", {"joint_group": {"name": name, "group": group}})
            self.assertTrue(result["ok"], result)
        result = self.card.dispatch("stream_joint_match", {})
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["max_image_skew_ms"], 0.)
        self.assertEqual(result["hardware_commands_sent"], 0)
        self.card.dispatch("stream_reset", {})
        self.assertEqual(self.card.dispatch("stream_joint_match", {})["code"], "VISUAL_FEEDBACK_MISSING")

    def test_subnanosecond_rounding_does_not_look_future(self):
        self.now = 1024.12
        stamp = 1024.0000000001
        self.pair(stamp, 1000, skew=0.)
        self.assertTrue(self.observe(stamp)["ok"])

    def test_history_capacity_and_conflicting_stamp(self):
        history = ObservationHistory(lambda: self.now, capacity=2)
        for stamp in (100., 100.1, 100.2):
            history.push(RGB, stamp, self.rgb)
        self.assertEqual(history.status()["rgb_frames"], 2)
        with self.assertRaises(ValueError):
            history.push(RGB, 100.2, b"different")

    def test_epoch_stamp_and_target_loss_invalidates_feedback(self):
        self.now = 1797393331.0
        stamp = 1797393330.2315187
        self.pair(stamp, 1000)
        result = self.observe(stamp)
        self.assertTrue(result["ok"], result)
        self.pair(stamp + .5, 1000)
        self.assertEqual(self.observe(stamp + .5, label="cup")["code"], "TARGET_NOT_FOUND")
        self.assertIsNone(self.card.dispatch("stream_status", {})["latest_feedback"])
        self.assertEqual(self.observe(stamp)["code"], "OLD_DETECTION")


if __name__ == "__main__":
    unittest.main()
