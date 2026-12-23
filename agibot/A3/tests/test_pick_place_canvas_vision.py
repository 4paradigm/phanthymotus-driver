"""Exercise the real canvas start/config/info contract with fake core ROS subscriptions."""
import io
import json
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

import numpy as np
from PIL import Image

from agibot.A3.pick_place import PickPlacePlugin
from agibot.A3.pick_place.demo import fixture
from agibot.A3.pick_place.streaming import RGB, DEPTH
from agibot.A3.cameras import stream_id


class Core:
    def __init__(self):
        self.callbacks = {}
        self.destroyed = []

    def create_subscription(self, kind, topic, callback, qos):
        self.callbacks[topic] = callback
        return topic

    def destroy_subscription(self, subscription):
        self.destroyed.append(subscription)
        self.callbacks.pop(subscription, None)


class CanvasVisionTests(unittest.TestCase):
    def setUp(self):
        self.core = Core()
        self.card = PickPlacePlugin(nodes=SimpleNamespace(core=self.core), clock=lambda: 100.8)
        self.topics = ["/agibot_a3/camera_chest_front_d457_rgb/objects",
                       "/agibot_a3/camera_chest_front_d457_rgb", "/agibot_a3/camera_chest_front_d457_depth"]
        self.modules = {}
        for name, symbol in (("rclpy.qos", "qos_profile_sensor_data"),
                             ("sensor_msgs.msg", "CompressedImage"), ("std_msgs.msg", "String")):
            module = ModuleType(name)
            setattr(module, symbol, object())
            self.modules[name] = module
        self.stub = patch.dict(sys.modules, self.modules)
        self.stub.start()
        self.addCleanup(self.stub.stop)

    def configure(self):
        profile = fixture(100.)["profile"]
        profile.update(image_size=[640, 480], K=[500, 0, 320, 0, 500, 240, 0, 0, 1])
        provenance = {"clock_domain": "unix", "rectified": True, "depth_registered_to": RGB,
                      "vop_camera_id": stream_id(RGB), "calibration_id": profile["calibration_id"]}
        return self.card.dispatch("config", {"target_label": "fixture", "place_id": "tray",
            "profile_json": json.dumps(profile), "provenance_json": json.dumps(provenance)})

    def test_canvas_pipeline_matches_vop_message_contract(self):
        self.assertTrue(self.configure()["ok"])
        result = self.card.dispatch("start", {"input_topic": self.topics[0], "input_topics": self.topics})
        self.assertEqual({port["topic"] for port in result["topic_in"]}, set(self.topics))
        image = io.BytesIO()
        Image.new("RGB", (320, 240)).save(image, "JPEG")
        for topic, data, nanos in ((self.topics[1], image.getvalue(), 0),
                                   (self.topics[2], zlib.compress(np.full((480, 640), 1000, dtype="<u2").tobytes()), 5000000)):
            self.core.callbacks[topic](SimpleNamespace(data=data, header=SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=nanos))))
        self.core.callbacks[self.topics[0]](SimpleNamespace(data=json.dumps({"image_stamp": 100.,
            "timestamp": 100.8, "objects": [{"name": "fixture", "confidence": .9, "bbox": [100, 80, 160, 120]}]})))
        status = self.card.dispatch("stream_status", {})
        self.assertIsNotNone(status["latest_feedback"])
        self.assertEqual(status["hardware_commands_sent"], 0)
        self.assertIsNone(self.card.plan)
        self.assertIsNone(self.card.dispatch("info", {})["vision_error"])
        self.assertTrue(self.card.dispatch("inspect", {})["camera_subscription"])

    def test_disconnect_releases_subscriptions_and_ignores_old_callback(self):
        self.card.dispatch("start", {"input_topics": self.topics})
        old = self.core.callbacks[self.topics[1]]
        self.card.dispatch("stop", {})
        self.assertEqual(len(self.core.destroyed), 3)
        self.card.dispatch("start", {})
        old(SimpleNamespace(data=b"bad"))
        self.assertEqual(self.card.dispatch("stream_status", {})["rgb_frames"], 0)

    def test_missing_or_ambiguous_sources_are_rejected_before_subscribing(self):
        for topics in (self.topics[:1], self.topics + ["/other_rgb"]):
            result = self.card.dispatch("start", {"input_topics": topics})
            self.assertFalse(result["ok"])
            self.assertFalse(self.core.callbacks)

    def test_config_rejects_invalid_json_atomically_and_schema_has_ports(self):
        self.configure()
        result = self.card.dispatch("config", {"target_label": "cup", "profile_json": "[]"})
        self.assertFalse(result["ok"])
        self.assertEqual(self.card.dispatch("target_info", {})["target"]["target_label"], "fixture")
        tool = self.card.get_tool()
        self.assertEqual([p["format"] for p in tool["topic_in"]], ["data/json", "image/jpeg", "image/depth-zlib"])
        self.assertIn("target_label", tool["configSchema"]["properties"])


if __name__ == "__main__":
    unittest.main()
