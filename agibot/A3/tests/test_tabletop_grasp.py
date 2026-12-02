import json
import struct
import threading
import time
import unittest
import zlib
from io import BytesIO
from types import SimpleNamespace
from unittest.mock import Mock, patch

from agibot.A3 import device
from common.vendor_runtime import DriverBundle


RGB = "/a3/camera_chest_front_d457_rgb"
DEPTH = "/a3/camera_chest_front_d457_depth"
OBJECTS = RGB + "/objects"
CALIBRATION = {
    "rgb": {"size": [5, 5], "intrinsics": [100, 100, 2.5, 2.5]},
    "depth": {"size": [5, 5], "intrinsics": [100, 100, 2.5, 2.5], "scale_m": 0.001},
    "depth_to_rgb": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]],
    "rgb_to_torso": [[0, 0, 1, 0.1], [-1, 0, 0, 0], [0, -1, 0, 0.2]],
}


class TabletopGraspTests(unittest.TestCase):
    def setUp(self):
        self.core = Mock()
        self.callbacks = {}
        self.core.create_subscription.side_effect = self.subscribe
        self.nodes = SimpleNamespace(
            core=self.core, _String=str, _CompressedImage=bytes, sensor_qos=object(),
            wrapper_available=False,
            streams={
                "camera_chest_front_d457_rgb": {"topic": RGB},
                "camera_chest_front_d457_depth": {"topic": DEPTH},
            },
        )
        self.config = {"enabled": True, "calibration": CALIBRATION}
        with patch.object(device, "A3Nodes", return_value=self.nodes), patch.object(device, "A3Rpc"):
            self.bundle = DriverBundle(device.build_plugins(
                {"plugins": {"tabletop_grasp": self.config}}, "a3", None,
            ))
        self.assertIn("tabletop_grasp", [card["name"] for card in self.bundle.get_all_tools()])

    def subscribe(self, msg_type, topic, callback, qos):
        self.assertIs(qos, self.nodes.sensor_qos)
        self.callbacks[topic] = callback
        return topic

    def call(self, action, **args):
        return self.bundle.dispatch("tabletop_grasp", {"action": action, **args})

    def publish_scene(self, *, objects=None, depth_mm=600, depth_offset=0.0):
        stamp = time.time()
        if objects is None:
            objects = [{"name": "bottle", "position": [0, 0], "confidence": 0.9}]
        message = json.dumps({"objects": objects, "timestamp": stamp, "latency_ms": 0})
        self.callbacks[OBJECTS](SimpleNamespace(data=message))
        stamp += depth_offset
        self.callbacks[DEPTH](SimpleNamespace(
            data=zlib.compress(struct.pack("<25H", *([depth_mm] * 25))),
            format="16UC1; compressedDepth zlib",
            header=SimpleNamespace(stamp=SimpleNamespace(
                sec=int(stamp), nanosec=int((stamp % 1) * 1e9),
            )),
        ))
        return stamp - depth_offset

    def publish_rgb_window(self, stamp, colors):
        from PIL import Image

        for offset, color in zip((-0.4, -0.2, 0), colors):
            captured = stamp + offset
            image = BytesIO()
            Image.new("RGB", (32, 24), color).save(image, "JPEG")
            self.callbacks[RGB](SimpleNamespace(
                data=image.getvalue(), format="jpeg",
                header=SimpleNamespace(stamp=SimpleNamespace(
                    sec=int(captured), nanosec=int((captured % 1) * 1e9),
                )),
            ))

    def test_framework_registers_card_and_projects_live_target_in_torso_frame(self):
        definition = self.bundle.get_all_tools()[0]
        self.assertEqual(definition["name"], "tabletop_grasp")
        self.assertEqual([port["format"] for port in definition["topic_in"]],
                         ["data/json", "image/depth-zlib", "image/jpeg"])
        self.assertEqual(self.call("start", input_topics=[DEPTH, OBJECTS, RGB])["state"], "ready")
        self.publish_scene()
        result = self.call("preview", target="bottle")
        self.assertEqual(result["state"], "target_found")
        point = result["localization"]["point_torso_m"]
        for value, expected in zip(point, [0.7, 0.0, 0.2]):
            self.assertAlmostEqual(value, expected)

    def test_does_not_pair_different_camera_or_use_out_of_time_depth(self):
        with self.assertRaises(ValueError):
            self.call("start", input_topics=[DEPTH, "/other/camera/rgb/objects", RGB])
        self.call("start", input_topics=[OBJECTS, DEPTH, RGB])
        self.publish_scene(depth_offset=-0.6)
        result = self.call("preview", target="bottle")
        self.assertEqual(result["localization"]["state"], "depth_unsynchronized")

    def test_stopped_subscription_cannot_repopulate_target(self):
        self.call("start", input_topics=[OBJECTS, DEPTH, RGB])
        callback = self.callbacks[OBJECTS]
        self.publish_scene()
        self.call("stop")
        callback(SimpleNamespace(data=json.dumps({"objects": [{"name": "bottle"}]})))
        self.assertEqual(self.call("preview", target="bottle")["state"], "vision_unavailable")
        self.assertEqual(self.core.destroy_subscription.call_count, 3)

    def test_live_grasp_requires_motion_configuration(self):
        self.call("start", input_topics=[OBJECTS, DEPTH, RGB])
        self.publish_scene()
        result = self.call("grasp", target="bottle", confirm_motion=True)
        self.assertEqual(result["state"], "motion_unconfigured")

    def test_vop_error_invalidates_previous_detection(self):
        self.call("start", input_topics=[OBJECTS, DEPTH, RGB])
        self.publish_scene()
        self.callbacks[OBJECTS](SimpleNamespace(data=json.dumps({
            "available": False, "error": "detector_unavailable",
            "objects": [{"name": "bottle", "confidence": 0.9}],
        })))
        self.assertEqual(self.call("preview", target="bottle")["state"], "vision_unavailable")

    def test_moving_scene_never_calls_motion(self):
        card = self.bundle.plugins[0]
        card.motion = Mock()
        finished = threading.Event()
        card.notify = Mock(side_effect=lambda *_: finished.set())
        self.call("start", input_topics=[OBJECTS, DEPTH, RGB])
        self.publish_rgb_window(self.publish_scene(), ["black", "white", "black"])
        result = self.call("grasp", target="bottle", confirm_motion=True)
        self.assertEqual(result["state"], "running")
        self.assertTrue(finished.wait(2))
        self.assertEqual(self.call("info")["last_result"]["state"], "scene_unstable")
        card.motion.run.assert_not_called()

    def test_cancel_during_localization_prevents_motion(self):
        card = self.bundle.plugins[0]
        card.motion = Mock()
        started = threading.Event()
        resume = threading.Event()
        finished = threading.Event()
        card.notify = Mock(side_effect=lambda *_: finished.set())
        preview = card._preview

        def block_preview(*args, **kwargs):
            started.set()
            resume.wait(2)
            return preview(*args, **kwargs)

        card._preview = block_preview
        self.call("start", input_topics=[OBJECTS, DEPTH, RGB])
        self.publish_rgb_window(self.publish_scene(), ["black"] * 3)
        action = self.call("grasp", target="bottle", confirm_motion=True)
        try:
            self.assertTrue(started.wait(2))
            self.assertEqual(self.call("cancel"), {"state": "cancelling", "action_id": action["action_id"]})
        finally:
            resume.set()
        self.assertTrue(finished.wait(2))
        self.assertEqual(self.call("info")["last_result"]["state"], "cancelled")
        card.motion.run.assert_not_called()

    def test_stop_waits_for_cancelled_result(self):
        card = self.bundle.plugins[0]
        entered = threading.Event()

        def simulate_motion(label, point, cancel, refresh, publish_lock):
            entered.set()
            return {"state": "cancelled" if cancel.wait(2) else "failed"}

        card.motion = SimpleNamespace(run=simulate_motion)
        card.notify = Mock()
        self.call("start", input_topics=[OBJECTS, DEPTH, RGB])
        self.publish_rgb_window(self.publish_scene(), ["black"] * 3)
        self.assertEqual(self.call("grasp", target="bottle")["state"], "confirmation_required")
        action = self.call("grasp", target="bottle", confirm_motion=True)
        self.assertEqual(action["state"], "running")
        self.assertTrue(entered.wait(2))
        self.assertEqual(self.call("stop")["state"], "idle")
        terminal = self.call("info")["last_result"]
        self.assertEqual((terminal["action_id"], terminal["state"]), (action["action_id"], "cancelled"))
        card.notify.assert_called_once_with(action["action_id"], "cancelled", {"state": "cancelled"}, "tabletop_grasp")


if __name__ == "__main__":
    unittest.main()
