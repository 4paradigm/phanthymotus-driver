"""One event per visit, and none while the Q1 itself moves."""
import json
import random
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.vendor_runtime import DriverBundle, DualDomainROS2
from look import SETTINGS, LookCard, Watcher, people, settings

WIDTH, HEIGHT = 640, 464
FPS = 5
CAMERA_M, FOCAL_PX = 0.75, 430  # Rough Q1 camera height and focal length for the walks below.


def person(x, height, confidence=0.9, bottom=None):
    """A VOP object centered at x (share of the width) and this tall (share of the height)."""
    h = height * HEIGHT
    y2 = HEIGHT if bottom is None else bottom * HEIGHT
    y1, cx = y2 - h, x * WIDTH
    return {"name": "person", "confidence": confidence, "bbox": [cx - h / 5, y1, cx + h / 5, y2],
            "position": [round(cx / (WIDTH / 2) - 1, 3), round((y1 + y2) / HEIGHT - 1, 3)]}


def at(distance, side=0.0, tall=1.7):
    """A person standing this far ahead and to the right, as the camera sees them."""
    top = max(0.0, HEIGHT / 2 - (tall - CAMERA_M) * FOCAL_PX / distance) / HEIGHT
    bottom = min(HEIGHT, HEIGHT / 2 + CAMERA_M * FOCAL_PX / distance) / HEIGHT
    return person(0.5 + side * FOCAL_PX / distance / WIDTH, bottom - top, bottom=bottom)


class Scene:
    def __init__(self, seed=1, **config):
        self.watcher = Watcher(settings(config))
        self.random = random.Random(seed)
        self.now = 100.0
        self.events = []

    def run(self, seconds, place, moving=False):
        """*place* maps the elapsed seconds to the objects in view."""
        for i in range(round(seconds * FPS)):
            self.now += 1 / FPS
            objects = place(i / FPS)
            for item in objects:  # Detector jitter of a few pixels.
                item["bbox"][1] += self.random.uniform(-4, 4)
            seen = people({"objects": objects}, self.watcher.config["min_confidence"])
            event = self.watcher.update(seen, self.now, moving)
            if event:
                self.events.append(event)
        return len(self.events)


def walk(start, end, speed=1.0):
    return lambda t: [at(max(end, start - speed * t))]


def nobody(_):
    return []


class VisitTest(unittest.TestCase):
    def test_walking_up_and_stopping_is_one_event(self):
        for seed in range(20):
            scene = Scene(seed)
            self.assertEqual(scene.run(3, walk(4.5, 1.5)), 0, "still walking")
            self.assertEqual(scene.run(3, walk(1.5, 1.5)), 1)
            self.assertEqual(scene.run(120, walk(1.5, 1.5)), 1, "same visit")
            self.assertGreaterEqual(scene.events[0]["height"], SETTINGS["near_height"][0])

    def test_the_next_visitor_is_a_new_event(self):
        scene = Scene()
        scene.run(5, walk(3, 1.5))
        scene.run(2, nobody)
        self.assertEqual(scene.run(5, walk(1.5, 1.5)), 1, "hidden for a moment is the same visit")
        scene.run(4, nobody)
        self.assertEqual(scene.run(6, walk(3, 1.5)), 2)

    def test_passing_by_or_staying_away_is_silent(self):
        for seed in range(20):
            for distance in (1.2, 1.8, 2.5):
                scene = Scene(seed)
                scene.run(5, lambda t: [at(distance, 1.1 * t - 2.5)] if abs(1.1 * t - 2.5) < distance * .7 else [])
                self.assertEqual(scene.events, [], f"crossing at {distance} m")
        scene = Scene()
        self.assertEqual(scene.run(30, lambda t: [at(4.5)]), 0)
        self.assertEqual(scene.run(5, lambda t: [at(1.3 + 1.0 * t)]), 0, "walking away")

    def test_stepping_back_and_forth_at_the_edge_is_one_visit(self):
        scene = Scene()
        near = scene.watcher.config["near_height"]
        scene.run(60, lambda t: [person(0.5, near + (0.05 if int(t / 4) % 2 == 0 else -0.05))])
        self.assertEqual(len(scene.events), 1)

    def test_several_people_are_one_visit(self):
        scene = Scene()
        scene.run(20, lambda t: [at(1.5, -0.4), at(1.5, 0.4)])
        self.assertEqual(scene.events, [{"people": 2, "height": scene.events[0]["height"]}])

    def test_somebody_walking_behind_a_visitor_does_not_hide_them(self):
        scene = Scene()
        scene.run(4, lambda t: [at(1.5, -0.3), at(2.4, 1.1 * t - 2)])
        self.assertEqual(len(scene.events), 1)

    def test_a_gap_in_the_stream_does_not_end_a_visit(self):
        scene = Scene()
        scene.run(5, walk(1.5, 1.5))
        scene.now += 60
        self.assertEqual(scene.run(5, walk(1.5, 1.5)), 1)

    def test_one_detection_is_not_enough(self):
        scene = Scene(settle_s=0.3)
        self.assertEqual(scene.run(0.2, walk(1.5, 1.5)), 0)


class RobotMotionTest(unittest.TestCase):
    def test_nothing_fires_while_moving_or_shortly_after(self):
        scene = Scene()
        self.assertEqual(scene.run(20, walk(1.5, 1.5), moving=True), 0)
        self.assertEqual(scene.run(9, walk(1.5, 1.5)), 0, "between two motion steps")
        self.assertEqual(scene.run(3, walk(1.5, 1.5)), 1, "still there once the Q1 has settled")

    def test_quiet_time_can_be_turned_off(self):
        scene = Scene(quiet_s=0)
        scene.run(5, walk(1.5, 1.5), moving=True)
        self.assertEqual(scene.run(2, walk(1.5, 1.5)), 1)


class ParseTest(unittest.TestCase):
    def test_height_without_image_size_matches_image_size(self):
        for x, height, bottom in ((0.5, 0.9, 1.0), (0.1, 0.4, 0.5), (0.95, 0.3, 0.35)):
            frame = {"objects": [person(x, height, bottom=bottom)]}
            plain, = people(frame, 0.5)
            sized, = people({**frame, "image_size": [WIDTH, HEIGHT]}, 0.5)
            self.assertAlmostEqual(plain[0], x, places=2)
            self.assertAlmostEqual(plain[1], height, delta=0.01)
            self.assertAlmostEqual(sized[1], height, places=6)

    def test_only_confident_people_count(self):
        objects = [person(0.5, 0.9, confidence=0.4), {**person(0.5, 0.9), "name": "humanoid robot"},
                   "junk", {"name": "person"}]
        self.assertEqual(people({"objects": objects}, 0.5), [])

    def test_missing_boxes_are_reported(self):
        item = person(0.5, 0.9)
        del item["bbox"]
        self.assertIsNone(people({"objects": [item]}, 0.5))

    def test_settings_are_checked(self):
        self.assertEqual(settings({"near_height": 1, "_tool_name": "look"})["near_height"], 1.0)
        for bad in ({"near_height": 0.1}, {"settle_s": "1"}, {"leave_s": True}, {"quiet_s": float("nan")}):
            with self.assertRaises(ValueError):
                settings(bad)

    def test_bad_config_file_does_not_stop_the_driver(self):
        card = LookCard("q1", None, {"near_height": 7})
        self.assertEqual(card.watcher.config, {key: spec[0] for key, spec in SETTINGS.items()})


class CardTest(unittest.TestCase):
    TOPIC = "/primebot_q1/camera_rgb/objects"

    def setUp(self):
        from rclpy.node import Node
        from std_msgs.msg import String

        self.message_type = String
        self.ros = DualDomainROS2(91, 92)
        self.addCleanup(self.ros.shutdown)
        self.motion = {}
        self.card = LookCard("primebot_q1", self.ros, {"settle_s": 0.3, "quiet_s": 0, "leave_s": 1},
                             lambda: self.motion)
        self.bundle = DriverBundle([self.card])
        self.addCleanup(self.bundle.stop_all)
        self.peer = Node("test_look_peer", context=self.ros.ctx_core)
        self.addCleanup(self.peer.destroy_node)
        self.received = []
        self.peer.create_subscription(
            String, "/primebot_q1/look/events", lambda msg: self.received.append(json.loads(msg.data)), 10)
        self.vop = self.peer.create_publisher(String, self.TOPIC, 10)
        self.ros.executor_core.add_node(self.peer)
        self.ros.start_spin()

    def call(self, action, **args):
        return self.bundle.dispatch("look", {"action": action, **args})

    def send(self, text, seconds=0.0, until=None):
        deadline = time.monotonic() + seconds
        while True:
            self.vop.publish(self.message_type(data=text))
            time.sleep(0.05)
            if until is not None and until():
                return True
            if time.monotonic() >= deadline:
                return False

    def start(self):
        result = self.call("start", input_topic=self.TOPIC)
        self.assertEqual(result["state"], "running")
        self.assertTrue(self.send('{"objects": []}', 10, lambda: self.call("info")["input"] == "live"))

    def visitor(self, seconds, until=None):
        return self.send(json.dumps({"objects": [person(0.5, 0.9)]}), seconds, until)

    def test_event_reaches_core_once(self):
        self.start()
        self.assertTrue(self.visitor(10, lambda: self.received))
        self.visitor(1)
        event, = self.received
        self.assertEqual((event["event"], event["priority"], event["people"]), ("person_approached", 1, 1))
        info = self.call("info")
        self.assertEqual((info["events"], info["notified"], info["problem"]), (1, True, None))
        self.assertAlmostEqual(info["nearest_height"], 0.9, delta=0.02)

    def test_pause_and_watch(self):
        self.start()
        self.assertEqual(self.call("pause"), {"state": "running", "watching": False})
        self.visitor(1.5)
        self.assertEqual(self.received, [])
        self.assertEqual(self.call("watch"), {"state": "running", "watching": True})
        self.assertTrue(self.visitor(5, lambda: self.received), "whoever is waiting is announced")
        self.call("watch")
        self.assertTrue(self.visitor(5, lambda: len(self.received) == 2))

    def test_robot_motion_is_silent(self):
        self.start()
        for motion in ({"is_moving": True, "mode": "BIPED_WALK_RUN"},
                       {"is_moving": False, "mode": "BIPED_WHOLE_BODY_CTRL"},
                       {"is_moving": False, "mode": "BIPED_CUSTOM_UPPER"}):
            self.motion = motion
            self.visitor(0.8)
            self.assertTrue(self.call("info")["robot_moving"])
        self.assertEqual(self.received, [])
        self.motion = {"is_moving": False, "mode": "BIPED_WALK_RUN"}
        self.assertTrue(self.visitor(5, lambda: self.received))

    def test_a_mode_left_over_from_a_gesture_does_not_silence_watch(self):
        self.motion = {"is_moving": False, "mode": "BIPED_CUSTOM_UPPER"}
        self.start()
        self.call("pause")
        self.card.watcher.config["quiet_s"] = 60.0
        self.visitor(0.8)
        self.call("watch")
        self.assertTrue(self.visitor(5, lambda: self.received))

    def test_watch_keeps_the_quiet_time_after_a_walk(self):
        self.motion = {"is_moving": True, "mode": "BIPED_CUSTOM_UPPER"}
        self.start()
        self.card.watcher.config["quiet_s"] = 60.0
        self.visitor(0.5)
        self.motion = {"is_moving": False, "mode": "BIPED_CUSTOM_UPPER"}
        self.visitor(0.3)
        self.call("watch")
        self.visitor(1.5)
        self.assertEqual(self.received, [])

    def test_a_gesture_mode_that_never_ends_counts_as_standing(self):
        self.motion = {"is_moving": False, "mode": "BIPED_CUSTOM_UPPER"}
        with patch("look.GESTURE_S", 1.5):
            self.start()
            self.visitor(0.8)
            self.assertEqual(self.received, [])
            self.assertTrue(self.visitor(5, lambda: self.received))

    def test_bad_messages_do_not_stop_the_card(self):
        self.start()
        for text in ("not json", "[]", '{"objects": 3}', '{"objects": [{"name": "person", "confidence": 0.9}]}'):
            self.assertTrue(self.send(text, 5, lambda: self.call("info")["problem"]), text)
            self.assertTrue(self.send('{"objects": []}', 5, lambda: not self.call("info")["problem"]))
        self.assertTrue(self.visitor(5, lambda: self.received))

    def test_lifecycle(self):
        for action in ("watch", "pause", "start"):
            self.assertEqual(self.call(action)["state"], "error")
        self.assertEqual(self.call("info")["state"], "idle")
        self.start()
        self.assertEqual(self.call("start", input_topics=[self.TOPIC])["input"], "live", "already attached")
        self.assertEqual(self.call("config", near_height=0.95)["config"]["near_height"], 0.95)
        self.assertEqual(self.call("config", near_height=5)["state"], "error")
        self.visitor(1)
        self.assertEqual(self.received, [])
        self.assertEqual(self.call("stop")["state"], "idle")
        self.assertEqual(self.call("stop")["topic_in"], [])
        self.assertIsNone(self.call("other"))
        self.call("config", near_height=0.7)
        self.start()
        self.assertTrue(self.visitor(5, lambda: self.received))

    def test_core_offers_the_model_only_watch_and_pause(self):
        definition = self.card.get_tool()
        schema = definition["inputSchema"]
        self.assertEqual(definition["type"], "processor")
        self.assertEqual(schema["x-resource"], "look")
        # Core hides these lifecycle actions of a processor from the model.
        self.assertEqual(set(schema["properties"]["action"]["enum"]) - {"start", "stop", "info", "config"},
                         {"watch", "pause"})
        self.assertEqual(set(definition["configSchema"]["properties"]), set(SETTINGS))


class PackagingTest(unittest.TestCase):
    def test_card_is_packaged_and_listed(self):
        import yaml

        root = Path(__file__).resolve().parents[1]
        self.assertIn("COPY look.py primebot/q1/", (root / "Dockerfile").read_text())
        cards = yaml.safe_load((root / "driver.yaml").read_text())["cards"]
        self.assertIn({"name": "look", "type": "processor"}, cards)
        defaults = yaml.safe_load((root / "config.yaml").read_text())["look"]
        self.assertEqual(defaults, {key: spec[0] for key, spec in SETTINGS.items()})


if __name__ == "__main__":
    unittest.main()
